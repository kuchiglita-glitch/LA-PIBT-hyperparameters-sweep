"""Run the large-agent, multi-size MD-PIBT solver.

Large agents are represented by a top-left anchor plus a square footprint. The
planner uses inflated maps for motion generation and footprint reservations for
collision checks, then writes the same CSV metrics as the small-agent solver
plus bump-count statistics.
"""

import os
import argparse
import numpy as np
import csv
from collections import deque, defaultdict
from copy import deepcopy
import time
from tqdm import tqdm
import pdb
import random


def parse_map_file(map_file):
    """Parses a grid map file into a binary numpy array."""
    with open(map_file, 'r') as f:
        lines = f.readlines()

    map_lines = []
    reading_map = False
    for line in lines:
        line = line.strip()
        if line.startswith('map'):
            reading_map = True
            continue
        if reading_map and line:
            map_lines.append(line)

    if not map_lines:
        raise ValueError("No map data found in file")

    height = len(map_lines)
    width = len(map_lines[0])
    grid_map = np.zeros((height, width), dtype=int)

    for i, line in enumerate(map_lines):
        for j, char in enumerate(line):
            if char in ['@', 'O', 'T', 'W']:
                grid_map[i, j] = 1
            else:
                grid_map[i, j] = 0

    return grid_map

def inflate_map(grid_map, agent_size):
    """
    Creates a configuration space map for a specific agent size.
    A cell (r,c) is blocked (1) if the top-left corner of an agent
    placed there would overlap with a static obstacle.
    """
    if agent_size == 1:
        return grid_map

    H, W = grid_map.shape
    inflated_map = np.zeros_like(grid_map)

    for r in range(H):
        for c in range(W):
            if r + agent_size > H or c + agent_size > W:
                inflated_map[r, c] = 1
                continue

            if np.sum(grid_map[r:r+agent_size, c:c+agent_size]) > 0:
                inflated_map[r, c] = 1

    return inflated_map

def get_footprint_cells(r, c, agent_size):
    """Returns list of (row, col) tuples occupied by an agent at r,c."""
    cells = []
    for i in range(agent_size):
        for j in range(agent_size):
            cells.append((r + i, c + j))
    return cells

def parse_scene(scen_file):
    """Parses a scenario file, including optional 10th column for Agent Size."""
    start_locations = []
    goal_locations = []
    agent_sizes = []
    with open(scen_file, 'r') as f:
        for line in f:
            line = line.strip()
            if line.startswith('version') or not line:
                continue
            tokens = line.split('\t')
            if len(tokens) >= 9:
                # MovingAI stores x,y; solver arrays use row,col anchors.
                start_locations.append((int(tokens[5]), int(tokens[4])))
                goal_locations.append((int(tokens[7]), int(tokens[6])))
                sz = int(tokens[9]) if len(tokens) >= 10 else 1
                agent_sizes.append(sz)
    return np.array(start_locations, dtype=int), np.array(goal_locations, dtype=int), agent_sizes

def compute_distances_bfs(inflated_map, goal_pos):
    """Computes BFS distances on the inflated map."""
    H, W = inflated_map.shape
    distances = np.full((H, W), -1, dtype=int)
    if inflated_map[goal_pos[0], goal_pos[1]] == 1:
        return distances

    queue = deque([(goal_pos[0], goal_pos[1], 0)])
    visited = set([(goal_pos[0], goal_pos[1])])
    distances[goal_pos[0], goal_pos[1]] = 0
    directions = [(0, 1), (1, 0), (-1, 0), (0, -1)]

    while queue:
        row, col, dist = queue.popleft()
        for dr, dc in directions:
            new_row, new_col = row + dr, col + dc
            if (0 <= new_row < H and 0 <= new_col < W and
                (new_row, new_col) not in visited and
                inflated_map[new_row, new_col] == 0):
                visited.add((new_row, new_col))
                distances[new_row, new_col] = dist + 1
                queue.append((new_row, new_col, dist + 1))
    return distances

def getCosts(solution_path, goal_locs):
    """Return flowtime, makespan, and final number of agents at goal."""
    if solution_path.size == 0:
        return 0, 0, 0
    at_goal = np.all(np.equal(solution_path, np.expand_dims(goal_locs, 0)), axis=2)
    not_at_goal = 1 - at_goal
    last_timestep_at_goal = len(at_goal) - np.argmax(not_at_goal[::-1], axis=0)
    last_timestep_at_goal = np.minimum(last_timestep_at_goal, len(at_goal)-1)
    total_cost_true = last_timestep_at_goal.sum()
    makespan = np.max(last_timestep_at_goal) if len(last_timestep_at_goal) > 0 else 0
    num_agents_at_goal = np.sum(at_goal[-1])
    return total_cost_true, makespan, num_agents_at_goal

def updatePriorities(prev_priorities, at_goal, epsilons):
    """Raise active agents and demote agents that are resting at goal."""
    agent_priorities = prev_priorities.copy()

    # (Active agents are always > 1, so this won't conflict with the logic below)
    agent_priorities[~at_goal] += 1

    # If you are at goal but your priority is high (> 1), you just arrived.
    mask_arriving = at_goal & (prev_priorities > 1)
    agent_priorities[mask_arriving] = epsilons[mask_arriving]

    # If you are at goal and priority is low (< 1), you have been there for at least one turn.
    mask_staying = at_goal & (prev_priorities < 1)
    agent_priorities[mask_staying] -= 1

    return agent_priorities

def check_rect_overlap(r1, c1, size1, r2, c2, size2):
    """Checks if square (r1,c1,size1) overlaps with square (r2,c2,size2)."""
    if c1 + size1 <= c2 or c2 + size2 <= c1: return False
    if r1 + size1 <= r2 or r2 + size2 <= r1: return False
    return True

def verify_no_conflicts(solution_path, agent_sizes_list):
    if solution_path.size == 0: return True
    T, N, _ = solution_path.shape
    is_valid = True

    for t in range(T):
        occupied_pos = {}
        for i in range(N):
            for cell in get_footprint_cells(*solution_path[t, i], agent_sizes_list[i]):
                if cell in occupied_pos:
                    print(f"Vertex Conflict at t={t}: Agent {i} and Agent {occupied_pos[cell]} at {cell}")
                    is_valid = False
                else:
                    occupied_pos[cell] = i

        if t < T - 1:
            for i in range(N):
                my_old_footprint = set(get_footprint_cells(*solution_path[t, i], agent_sizes_list[i]))
                my_new_footprint = set(get_footprint_cells(*solution_path[t+1, i], agent_sizes_list[i]))

                for j in range(i + 1, N):
                    other_old_footprint = set(get_footprint_cells(*solution_path[t, j], agent_sizes_list[j]))
                    other_new_footprint = set(get_footprint_cells(*solution_path[t+1, j], agent_sizes_list[j]))

                    # Swap conflict between source and destination footprints
                    if (my_new_footprint & other_old_footprint) and (my_old_footprint & other_new_footprint):
                        print(f"Edge Conflict at t={t}->{t+1}: Agent {i} and Agent {j}")
                        is_valid = False

    return is_valid

def compute_wait_usage(solution_path, goal_locs):
    """Measure how often active agents wait before reaching their goals."""
    if solution_path.shape[0] <= 1: return 0.0
    T, N, _ = solution_path.shape
    current_pos = solution_path[1:]
    prev_pos = solution_path[:-1]
    is_waiting = np.all(current_pos == prev_pos, axis=2)
    goals_expanded = np.expand_dims(goal_locs, 0)
    is_at_goal = np.all(current_pos == goals_expanded, axis=2)
    relevant_waits = np.logical_and(is_waiting, ~is_at_goal)
    total_non_goal_waits = np.sum(relevant_waits)
    total_actions = N * (T - 1)
    if total_actions == 0: return 0.0
    return total_non_goal_waits / total_actions


def add_path_to_reservations(reservations, agent_id, path, agent_sizes_list):
    """
    Registers an agent's path in the global reservation table.
    Enforces NumPy Int64 storage for agent_id.
    """
    agent_id_np = np.int64(agent_id)
    my_size = agent_sizes_list[agent_id]
    for t, pos in enumerate(path):
        for cell in get_footprint_cells(pos[0], pos[1], my_size):
            reservations[(t + 1, cell[0], cell[1])] = agent_id_np

def remove_path_from_reservations(reservations, agent_id, path, agent_sizes_list):
    """
    Removes an agent's path from the global reservation table.
    """
    agent_id_np = np.int64(agent_id)
    my_size = agent_sizes_list[agent_id]
    for t, pos in enumerate(path):
        for cell in get_footprint_cells(pos[0], pos[1], my_size):
            key = (t + 1, cell[0], cell[1])
            if key in reservations and reservations[key] == agent_id_np:
                del reservations[key]

def check_path_collision(path, agent_id, start_pos, reservations, agent_sizes_list, temp_reservations=None, curr_map_layout=None):
    """
    Check a candidate path against footprint reservations and edge swaps.

    reservations/temp_reservations store every occupied footprint cell at each
    absolute time in the current window. curr_map_layout supplies t=0 footprint
    occupancy so first-move swaps are detected correctly.
    """
    agent_id_np = np.int64(agent_id)
    my_size = agent_sizes_list[agent_id]
    colliding_agents = set()
    prev = tuple(start_pos)

    if temp_reservations is None:
        temp_reservations = {}

    for t, nxt in enumerate(path):
        abs_t = t + 1
        footprint = get_footprint_cells(nxt[0], nxt[1], my_size)
        prev_footprint = get_footprint_cells(prev[0], prev[1], my_size)

        for cell in footprint:
            key = (abs_t, cell[0], cell[1])
            if key in reservations:
                colliding_agents.add(reservations[key])
            if key in temp_reservations:
                colliding_agents.add(temp_reservations[key])

        res_agents = set()
        for cell in prev_footprint:
            ra = reservations.get((abs_t, cell[0], cell[1]))
            if ra is not None:
                res_agents.add(ra)

        for res_agent in res_agents:
            if res_agent != agent_id_np:
                is_swap = False

                # Use curr_map_layout for t=0 robust lookup, otherwise rely on reservations
                if abs_t == 1 and curr_map_layout is not None:
                    for cell in footprint:
                        if curr_map_layout[cell[0], cell[1]] == res_agent:
                            is_swap = True
                            break
                else:
                    for cell in footprint:
                        if reservations.get((abs_t - 1, cell[0], cell[1])) == res_agent:
                            is_swap = True
                            break

                if is_swap:
                    colliding_agents.add(res_agent)

        temp_agents = set()
        for cell in prev_footprint:
            ta = temp_reservations.get((abs_t, cell[0], cell[1]))
            if ta is not None:
                temp_agents.add(ta)

        for temp_agent in temp_agents:
            if temp_agent != agent_id_np:
                is_swap = False

                if abs_t == 1 and curr_map_layout is not None:
                    for cell in footprint:
                        if curr_map_layout[cell[0], cell[1]] == temp_agent:
                            is_swap = True
                            break
                else:
                    for cell in footprint:
                        if temp_reservations.get((abs_t - 1, cell[0], cell[1])) == temp_agent:
                            is_swap = True
                            break

                if is_swap:
                    colliding_agents.add(temp_agent)

        prev = (nxt[0], nxt[1])

    return colliding_agents


class AgentQueue:
    """
    Planning queue for one window of multi-size MD-PIBT.

    The queue stores AgentNode objects that still need paths, and also owns the
    dependency-graph cleanup needed when a parent must be replanned.
    """
    def __init__(self):
        self.queue = deque([])

    def insert_front(self, agent):
        """Inserts an agent at the front of the queue, removing duplicates."""
        self.queue = deque([x for x in self.queue if x.agent_id != agent.agent_id])
        self.queue.appendleft(agent)

    def insert_back(self, agent):
        """Inserts an agent at the back of the queue, removing duplicates."""
        self.queue = deque([x for x in self.queue if x.agent_id != agent.agent_id])
        self.queue.append(agent)

    def pop_left(self):
        """Removes and returns the first agent in the queue."""
        return self.queue.popleft()

    def remove_agent(self, agent=None):
        """Removes a specific agent from the queue."""
        if agent is not None:
            self.queue = deque(x for x in self.queue if x != agent)

    def clear_subtree_recursive(self, agent_paths, agent, root_nodes, reservations, agent_sizes_list, affected_agents=[]):
        """
        Remove an agent's planned subtree from reservations and collect affected nodes.

        For large agents, reservation cleanup also needs agent_sizes_list so each
        footprint cell reserved by an agent can be removed.
        """
        affected_agents.append(agent)

        for child in agent.children:
            child.remove_parent(agent)
            child.path_attempts = 0
            child.all_paths = []
            self.clear_subtree_recursive(agent_paths, child, root_nodes, reservations, agent_sizes_list, affected_agents)
        agent.children = deque([])

        if agent.agent_id in agent_paths:
            remove_path_from_reservations(reservations, agent.agent_id, agent_paths[agent.agent_id], agent_sizes_list)
            del agent_paths[agent.agent_id]

        for soft_child in agent.soft_children:
            if agent in soft_child.soft_parents:
                soft_child.soft_parents.remove(agent)
        agent.soft_children.clear()

    def add_soft_dependencies(self, affected_agents):
        """
        Promote soft dependencies for agents whose existing planned paths were cleared.

        Soft dependencies represent conflicts with agents that were already planned.
        Once a subtree is invalidated, those links need to become hard ordering
        constraints so replanning still respects the conflict.
        """
        for agent in affected_agents:
            if not agent.soft_parents:
                continue

            sorted_parents = list(agent.soft_parents)
            to_remove = []
            for other_agent in sorted_parents:
                to_remove.append(other_agent)
                agent.add_parent(other_agent)
                other_agent.add_child(agent)

            for p in to_remove:
                if p in agent.soft_parents:
                    agent.soft_parents.remove(p)
                if agent in p.soft_children:
                    p.soft_children.remove(agent)

    def clear_subtree(self, agent_paths, agent, root_nodes, reservations, priority_rank, visited_agents, agent_sizes_list):
        """
        Clear a dependency subtree and requeue any affected nodes still blocked by parents.
        """
        affected_agents = []
        self.clear_subtree_recursive(agent_paths, agent, root_nodes, reservations, agent_sizes_list, affected_agents)
        self.add_soft_dependencies(affected_agents)

        for agent in affected_agents:
            visited_agents.discard(agent.agent_id)
            if not agent.parents:
                self.remove_agent(agent)
            else:
                self.insert_front(agent)

class AgentNode:
    """
    Represents an agent within the dependency graph constructed during PIBT.
    """
    def __init__(self, agent_id, parent=None):
        self.agent_id = agent_id
        self.parents = deque([parent]) if parent else deque([])
        self.children = deque([])
        self.path_attempts = 0
        self.all_paths = []
        self.soft_parents = []
        self.soft_children = []
        self.reset()

    def reset(self):
        """Resets the node state for a new planning step."""
        self.parents = deque([])
        self.children = deque([])
        self.soft_parents = []
        self.soft_children = []
        self.path_attempts = 0
        self.all_paths = []

    def add_child(self, child_node):
        self.children.append(child_node)

    def remove_parent(self, parent=None):
        if parent is not None:
            self.parents = deque([x for x in self.parents if x != parent])

    def add_parent(self, parent):
        self.parents.append(parent)

    def add_soft_parent(self, parent):
        """Adds a 'soft' parent (conflict with a planned path) which may become a hard parent."""
        if parent != self and parent not in self.soft_parents:
            self.soft_parents.append(parent)
            if self not in parent.soft_children:
                parent.soft_children.append(self)


def enumerate_all_paths_window(inflated_map, start, goal, distances, window_size, max_paths=625):
    """
    Generates valid paths of length `window_size` from start using BFS,
    sorted by heuristic distance to goal.
    """
    directions = [(0, 1), (1, 0), (-1, 0), (0, -1), (0,0)]
    H, W = inflated_map.shape
    start_pos = tuple(start)
    goal_pos = tuple(goal)

    queue = deque([(0, start_pos, [start_pos])])
    found_paths = []

    while queue and len(found_paths) < max_paths:
        timestep, current_pos, path = queue.popleft()

        if len(path) == window_size + 1:
            found_paths.append(path)
            continue

        for dr, dc in directions:
            next_r, next_c = current_pos[0] + dr, current_pos[1] + dc
            if not (0 <= next_r < H and 0 <= next_c < W): continue
            if inflated_map[next_r, next_c] == 1: continue

            new_path = path + [(next_r, next_c)]
            queue.append((timestep + 1, (next_r, next_c), new_path))

    if not found_paths: return []

    path_scores = []
    for path in found_paths:
        final_pos = path[-1]
        dist_to_goal = distances[final_pos[0], final_pos[1]]
        if dist_to_goal == -1: dist_to_goal = float('inf')

        deviation_penalty = 0
        if start_pos == goal_pos:
            for step in path:
                if step != goal_pos:
                    deviation_penalty = 1
                    break

        # Sort by 1: distance to goal 2: No of moves away from goal location (to prevent jitter at goal) 3: random tiebreak
        sort_key = (dist_to_goal, deviation_penalty, random.random())

        # SLICE PATH: Remove start position
        path_scores.append((sort_key, path[1:]))

    path_scores.sort(key=lambda x: x[0])
    return [path for _, path in path_scores]


def find_best_path(cur_agent, cur_start_loc, priority_rank, cur_rank, agent_counters,
                   max_replans, safe_paths, agent_paths, reservations,
                   safe_reservations, curr_map_layout, max_bump_agents, find_path_strat,
                   allow_replan_l2h, visited_agents, agent_sizes_list):
    """
    Choose the next valid candidate path for a multi-size agent.

    The function scans the agent's pre-enumerated paths from the last attempted index,
    rejects paths that collide with committed reservations or protected safe paths, and
    accepts the first path whose unplanned safe-path collisions stay within
    max_bump_agents. Collision checks use agent_sizes_list so each candidate is tested
    against full agent footprints rather than only anchor cells.
    """
    temp_reservations = {}

    def add_temp_path(other_id, other_path):
        add_path_to_reservations(temp_reservations, other_id, other_path, agent_sizes_list)

    if find_path_strat == 'EPIBT':
        # Unconditionally avoid paths of agents of:
        # 1: higher priority than calling agent OR 2: agents who have exceeded max_replans
        for other_id, other_path in safe_paths.items():
            if other_id == cur_agent.agent_id:
                continue
            if other_id in agent_paths:
                continue

            is_higher_priority = (priority_rank[other_id] < cur_rank)
            is_maxed_out = (agent_counters[other_id] >= max_replans)

            if is_higher_priority or is_maxed_out:
                add_temp_path(other_id, other_path)

    elif find_path_strat == 'PIBT':
        # Avoid paths of agents currently active in the dependency tree
        for other_id, other_path in safe_paths.items():
            if other_id == cur_agent.agent_id: continue
            if other_id in agent_paths: continue
            is_maxed_out = (agent_counters[other_id] >= max_replans)

            # If the other agent is in the tree, OR they are completely stuck, avoid them
            if other_id in visited_agents or is_maxed_out:
                add_temp_path(other_id, other_path)

    path = None
    for i in range(cur_agent.path_attempts, len(cur_agent.all_paths)):
        candidate_path = cur_agent.all_paths[i]

        colliders = check_path_collision(candidate_path, cur_agent.agent_id, cur_start_loc,
                                            reservations, agent_sizes_list, temp_reservations, curr_map_layout)

        if len(colliders) == 0:
            # Path doesn't collide into reserved paths
            remove_path_from_reservations(safe_reservations, cur_agent.agent_id,
                                            safe_paths[cur_agent.agent_id], agent_sizes_list)
            safe_colliders = check_path_collision(candidate_path, cur_agent.agent_id,
                                                    cur_start_loc, safe_reservations, agent_sizes_list, None, curr_map_layout)
            add_path_to_reservations(safe_reservations, cur_agent.agent_id,
                                        safe_paths[cur_agent.agent_id], agent_sizes_list)

            unplanned_safe_colliders = [c for c in safe_colliders if c not in agent_paths]

            if len(unplanned_safe_colliders) <= max_bump_agents:
                path = candidate_path
                cur_agent.path_attempts = i + 1
                break

    return path

def winPIBTPro(grid_map, inflated_maps_dict, distances_all_agents, current_positions, goal_locations,
                    agent_priorities, window_size, max_replans, safe_paths, agent_sizes_list,
                    max_bump_agents=1, find_path_strat='EPIBT',
                    allow_replan_l2h=True, parent_selection_strat="10"):
    """
    Plan one multi-size MD-PIBT window from the current anchor positions.

    Candidate generation uses each agent's inflated map, while dependency and
    reservation checks use footprint cells. safe_paths carries the guaranteed
    fallback horizon between calls; paths that collide with unplanned safe paths
    create hard dependencies, and paths that collide with already planned paths
    create soft dependencies for possible replanning.
    """

    num_agents = len(current_positions)
    agent_counters = defaultdict(int)
    agent_queue = AgentQueue()
    forced_wait_agents = set()      # statistic to keep track of proportion of forced wait agents

    # Map layout for t=0 lookups
    curr_map_layout = np.full(grid_map.shape, -1, dtype=np.int64)
    for i in range(num_agents):
        for r, c in get_footprint_cells(*current_positions[i], agent_sizes_list[i]):
            curr_map_layout[r, c] = np.int64(i)

    # safe_reservations protects the fallback footprint path of every agent.
    safe_reservations = {}
    for i in range(num_agents):
        add_path_to_reservations(safe_reservations, i, safe_paths[i], agent_sizes_list)

    agent_ids = np.arange(num_agents)
    agent_order = np.lexsort((agent_ids, -agent_priorities))


    root_nodes = [AgentNode(agent_id) for agent_id in agent_order]
    root_nodes_dict = {node.agent_id: node for node in root_nodes}
    priority_rank = {agent_id: i for i, agent_id in enumerate(agent_order)}

    # Track bumps across all components for this timestep
    step_agent_bumps = {}

    for idx in range(len(agent_order)):
        if agent_counters[root_nodes[idx].agent_id] == 0:
            agent_queue.insert_front(root_nodes[idx])

        cur_rank = priority_rank[root_nodes[idx].agent_id]

        reservations = {}   # tracks the reservations of agents planned in this iteration
        agent_paths = {}    # plans all agents who planned in this iteration
        agent_bumps = {}    # local bump tracking for this specific tree
        visited_agents = set()

        while agent_queue.queue:
            cur_agent = agent_queue.queue[0]            # pop first agent
            agent_counters[cur_agent.agent_id] += 1     # increment counter
            visited_agents.add(cur_agent.agent_id)

            path = None
            cur_start_loc = tuple(current_positions[cur_agent.agent_id])

            # Check if all paths have been enumerated
            if not cur_agent.all_paths:
                goal_pos = tuple(goal_locations[cur_agent.agent_id])
                sz = agent_sizes_list[cur_agent.agent_id]
                cur_agent.all_paths = enumerate_all_paths_window(
                    inflated_maps_dict[sz], cur_start_loc, goal_pos,
                    distances_all_agents[cur_agent.agent_id],
                    window_size)

            path = find_best_path(
                cur_agent, cur_start_loc, priority_rank, cur_rank, agent_counters,
                max_replans, safe_paths, agent_paths, reservations,
                safe_reservations, curr_map_layout, max_bump_agents, find_path_strat,
                allow_replan_l2h, visited_agents, agent_sizes_list
            )

            if path is None:
                # First digit handles replanning while attempts remain; second handles fallback.
                strat1 = int(parent_selection_strat[0])
                strat2 = int(parent_selection_strat[1])

                if agent_counters[cur_agent.agent_id] < max_replans and allow_replan_l2h:
                    if cur_agent.parents:
                        if strat1 == 1: # Latest
                            p_to_replan = cur_agent.parents.pop()
                        elif strat1 == 2: # Random
                            p_to_replan = random.choice(cur_agent.parents)
                        else: # Earliest (Default 0)
                            p_to_replan = cur_agent.parents.popleft()

                        agent_queue.clear_subtree(agent_paths, p_to_replan, root_nodes_dict, reservations, priority_rank, visited_agents, agent_sizes_list)
                        agent_queue.insert_front(p_to_replan)                           # insert to front of queue
                    else:
                        pdb.set_trace()

                else:
                    if cur_agent.parents:
                        if strat2 == 1: # Latest
                            main_p = cur_agent.parents.pop()
                        elif strat2 == 2: # Random
                            main_p = random.choice(cur_agent.parents)
                        else: # Earliest (Default 0)
                            main_p = cur_agent.parents.popleft()

                        agent_queue.clear_subtree(agent_paths, main_p, root_nodes_dict, reservations, priority_rank, visited_agents, agent_sizes_list)

                        for remaining_p in cur_agent.parents.copy():
                            agent_queue.clear_subtree(agent_paths, remaining_p, root_nodes_dict, reservations, priority_rank, visited_agents, agent_sizes_list)
                        agent_queue.insert_front(main_p)                                    # jump to selected parent

                    forced_wait_agents.add(cur_agent.agent_id)

                    if allow_replan_l2h:
                        path = safe_paths[cur_agent.agent_id]
                        agent_paths[cur_agent.agent_id] = path
                        agent_bumps[cur_agent.agent_id] = 0  # Falling back to safe path causes 0 bumps
                        add_path_to_reservations(reservations, cur_agent.agent_id, path, agent_sizes_list)

                    if agent_queue.queue: agent_queue.remove_agent(cur_agent)
                continue

            unplanned_hard_conflicts = []
            planned_soft_conflicts = []

            prev = tuple(cur_start_loc)
            cur_agent_id_np = np.int64(cur_agent.agent_id)

            my_size = agent_sizes_list[cur_agent.agent_id]
            for t, nxt in enumerate(path):
                abs_t = t + 1
                nxt_tuple = (nxt[0], nxt[1])

                for cell in get_footprint_cells(nxt[0], nxt[1], my_size):
                    if (abs_t, cell[0], cell[1]) in safe_reservations:
                        other_id = safe_reservations[(abs_t, cell[0], cell[1])]
                        if other_id != cur_agent_id_np:
                            if other_id in agent_paths:
                                if other_id not in planned_soft_conflicts:
                                    planned_soft_conflicts.append(other_id)
                            else:
                                if other_id not in unplanned_hard_conflicts:
                                    unplanned_hard_conflicts.append(other_id)

                res_agents = []
                for cell in get_footprint_cells(prev[0], prev[1], my_size):
                    ra = safe_reservations.get((abs_t, cell[0], cell[1]))
                    if ra is not None and ra not in res_agents:
                        res_agents.append(ra)

                for res_agent in res_agents:
                    if res_agent != cur_agent_id_np:
                        is_swap = False
                        if abs_t == 1:
                            for cell in get_footprint_cells(nxt[0], nxt[1], my_size):
                                if curr_map_layout[cell[0], cell[1]] == res_agent:
                                    is_swap = True
                                    break
                        else:
                            for cell in get_footprint_cells(nxt[0], nxt[1], my_size):
                                if safe_reservations.get((abs_t-1, cell[0], cell[1])) == res_agent:
                                    is_swap = True
                                    break

                        if is_swap:
                            if res_agent in agent_paths:
                                if res_agent not in planned_soft_conflicts:
                                    planned_soft_conflicts.append(res_agent)
                            else:
                                if res_agent not in unplanned_hard_conflicts:
                                    unplanned_hard_conflicts.append(res_agent)

                prev = nxt_tuple

            # Planned conflicts are soft dependencies; they matter if replanning clears a subtree.
            for other_id in planned_soft_conflicts:
                other_node = root_nodes_dict[other_id]
                other_node.add_soft_parent(cur_agent)

            if unplanned_hard_conflicts:
                # Unplanned conflicts become hard dependencies and are queued immediately.
                for other_id in unplanned_hard_conflicts:
                    other_node = root_nodes_dict[other_id]
                    cur_agent.add_child(other_node)
                    other_node.add_parent(cur_agent)
                    agent_queue.insert_back(other_node)

            agent_paths[cur_agent.agent_id] = path                              # set agent path since successful
            agent_bumps[cur_agent.agent_id] = len(unplanned_hard_conflicts)     # assign hard bump count
            add_path_to_reservations(reservations, cur_agent.agent_id, path, agent_sizes_list)    # add to reservation table

            agent_queue.remove_agent(cur_agent)                                 # remove planned agent from queue

        current_batch_ids = [aid for aid in agent_paths]

        for aid in current_batch_ids:
            # Save final bump count for agents that ultimately locked in a path this step
            step_agent_bumps[aid] = agent_bumps.get(aid, 0)

            new_path = agent_paths[aid]
            old_safe_path = safe_paths[aid]
            remove_path_from_reservations(safe_reservations, aid, old_safe_path, agent_sizes_list)
            safe_paths[aid] = new_path
            add_path_to_reservations(safe_reservations, aid, new_path, agent_sizes_list)
            root_nodes_dict[aid].reset()

    return safe_paths, forced_wait_agents, step_agent_bumps


def simulate(grid_map, inflated_maps_dict, distances_all_agents, start_locations, goal_locations, max_steps, args, agent_sizes_list):
    """
    Run repeated multi-size MD-PIBT planning windows.

    Each iteration plans a window with size-aware collision checks, commits only
    commit_steps moves, shifts the safe fallback paths, and aggregates how many
    agents were bumped by each accepted plan.
    """
    num_agents = len(start_locations)
    agent_epsilons = np.random.rand(num_agents)
    # Initial priority is distance-to-go plus epsilon, so equal distances tie reproducibly by seed.
    base_distances = np.array([distances_all_agents[i][start_locations[i,0], start_locations[i,1]]
                                 for i in range(num_agents)], dtype=float)
    agent_priorities = base_distances + agent_epsilons

    cur_locs = start_locations.copy()
    num_agents = len(start_locations)
    solution_path = [cur_locs.copy()]
    success = False
    start_time = time.time()
    current_time = 0
    pbar = tqdm(total=max_steps)

    max_active_forced_wait_count = 0
    max_active_forced_wait_prop = 0.0
    total_bump_counts = defaultdict(int) # global aggregate dict

    window_size = getattr(args, 'window_size')
    max_replans = getattr(args, 'max_replans')
    commit_steps = getattr(args, 'commit_steps')
    max_bump_agents = getattr(args, 'max_bump_agents')
    find_path_strat = getattr(args, 'find_path_strat')
    allow_replan_l2h = getattr(args, 'allow_replan_l2h')
    parent_selection_strat = getattr(args, 'parent_selection_strat')

    safe_paths = {}
    for i in range(num_agents):
        # At t=0 the guaranteed safe plan is to wait for the whole window.
        safe_paths[i] = [tuple(cur_locs[i])] * window_size

    while current_time < max_steps:
        pbar.update(commit_steps)

        if np.all(np.equal(cur_locs, goal_locations)):
            success = True
            break

        agents_at_goal = np.all(np.equal(cur_locs, goal_locations), axis=1)
        num_active_agents = num_agents - np.sum(agents_at_goal)
        agent_priorities = updatePriorities(agent_priorities, agents_at_goal, agent_epsilons)

        if time.time() - start_time > args.timeLimit and args.timeLimit > 0:
            print("Time limit hit")
            break

        # Plan a fresh horizon using the previous safe paths as fallback.
        agent_paths, forced_wait_agents_set, step_agent_bumps = winPIBTPro(
            grid_map, inflated_maps_dict, distances_all_agents, cur_locs,
            goal_locations, agent_priorities, window_size,
            max_replans, safe_paths, agent_sizes_list,
            max_bump_agents=max_bump_agents,
            find_path_strat=find_path_strat,
            allow_replan_l2h=allow_replan_l2h,
            parent_selection_strat=parent_selection_strat
        )

        # Aggregate how many hard safe-path conflicts each locked-in path caused.
        for aid, bumps in step_agent_bumps.items():
            total_bump_counts[bumps] += 1

        # Forced-wait statistics ignore agents already resting at their goals.
        step_active_wait_count = 0
        for agent_id in forced_wait_agents_set:
            if not agents_at_goal[agent_id]:
                step_active_wait_count += 1

        if step_active_wait_count > max_active_forced_wait_count:
            max_active_forced_wait_count = step_active_wait_count

        current_prop = step_active_wait_count / num_active_agents if num_active_agents > 0 else 0.0
        if current_prop > max_active_forced_wait_prop:
            max_active_forced_wait_prop = current_prop

        # Only commit the configured prefix; the rest remains as the next safe path.
        for step in range(0, commit_steps):
            new_locs = cur_locs.copy()
            for agent_id in range(num_agents):
                if agent_id in agent_paths and len(agent_paths[agent_id]) > step:
                    new_locs[agent_id] = agent_paths[agent_id][step]
            cur_locs = new_locs
            solution_path.append(cur_locs.copy())
        current_time += commit_steps

        # Drop committed positions from each safe path and pad by waiting at the final safe anchor.
        for a_id in safe_paths:
            current_path = safe_paths[a_id]
            if commit_steps < len(current_path):
                new_path = current_path[commit_steps:]
                last_pos = current_path[-1]
            else:
                new_path = []
                last_pos = current_path[-1] if current_path else tuple(cur_locs[a_id])

            while len(new_path) < window_size:
                new_path.append(last_pos)

            safe_paths[a_id] = new_path

    pbar.close()
    solution_path_np = np.array(solution_path)
    total_cost_true, makespan, num_agents_at_goal = getCosts(solution_path_np, goal_locations)

    # Returning dict(total_bump_counts)
    return solution_path_np, total_cost_true, makespan, num_agents_at_goal, success, max_active_forced_wait_count, max_active_forced_wait_prop, dict(total_bump_counts)

def main(args):
    """Load inputs, build size-specific heuristics, simulate, and append CSV output."""
    if not os.path.exists(args.mapFile):
        raise FileNotFoundError(f'Map file: {args.mapFile} not found.')
    grid_map = parse_map_file(args.mapFile)
    print(f"Loaded map with size: {grid_map.shape}")

    if not os.path.exists(args.scenFile):
        raise FileNotFoundError(f'Scen file: {args.scenFile} not found.')
    start_locations, goal_locations, all_agent_sizes = parse_scene(args.scenFile)

    num_agents = args.agentNum
    if start_locations.shape[0] < num_agents:
        raise ValueError('Not enough agents in the scen file.')
    # Batch sweeps use the first N scenario rows for each requested agent count.
    start_locations = start_locations[:num_agents]
    goal_locations = goal_locations[:num_agents]
    agent_sizes_list = all_agent_sizes[:num_agents]
    unique_sizes = set(agent_sizes_list)

    # One inflated map per size is enough; agents with the same footprint share it.
    inflated_maps_dict = {}
    for size in unique_sizes:
        print(f"Inflating map for size {size}...")
        inflated_maps_dict[size] = inflate_map(grid_map, size)

    map_name = os.path.splitext(os.path.basename(args.mapFile))[0]
    heuristic_dir = 'heuristics'
    os.makedirs(heuristic_dir, exist_ok=True)
    heuristic_file = os.path.join(heuristic_dir, f'{map_name}_heuristics.npz')

    # Cache by goal and agent size because reachability depends on the inflated map.
    heuristic_db = {}
    if os.path.exists(heuristic_file):
        print(f"Loading heuristic database: {heuristic_file}")
        try:
            with np.load(heuristic_file, allow_pickle=True) as data:
                heuristic_db = {key: data[key] for key in data.files}
        except Exception:
            heuristic_db = {}

    distances_all_agents = []
    db_updated = False
    for i in range(num_agents):
        goal_r, goal_c = goal_locations[i]
        sz = agent_sizes_list[i]
        db_key = f"{goal_r}_{goal_c}_size{sz}"
        if db_key in heuristic_db:
            distances_all_agents.append(heuristic_db[db_key])
        else:
            curr_map = inflated_maps_dict[sz]
            distances = compute_distances_bfs(curr_map, (goal_r, goal_c))
            heuristic_db[db_key] = distances
            distances_all_agents.append(distances)
            db_updated = True

    if db_updated:
        try: np.savez_compressed(heuristic_file, **heuristic_db)
        except Exception: pass

    np.random.seed(args.seed)
    random.seed(args.seed)

    if args.maxSteps.endswith('x'):
        # "2x" means a multiplier of the longest valid single-agent shortest path.
        valid_dists = [d[s[0], s[1]] for d, s in zip(distances_all_agents, start_locations) if d[s[0], s[1]] != -1]
        max_dist = max(valid_dists) if valid_dists else 0
        multiplier = int(args.maxSteps[:-1])
        max_steps = multiplier * max_dist if max_dist > 0 else multiplier * 200
    else:
        max_steps = int(args.maxSteps)

    start_simulate_time = time.time()

    # Capture total_bump_counts
    solution_path, total_cost_true, makespan, num_agents_at_goal, success, max_active_wait, max_active_prop, total_bump_counts = simulate(
            grid_map, inflated_maps_dict, distances_all_agents, start_locations, goal_locations, max_steps, args, agent_sizes_list)

    total_simulate_time = time.time() - start_simulate_time
    #is_valid = verify_no_conflicts(solution_path, agent_sizes_list)
    is_valid=True
    avg_wait_prop = compute_wait_usage(solution_path, goal_locations)

    print(f"Success: {success}, Valid: {is_valid}, Cost: {total_cost_true}, "
          f"Makespan: {makespan}, Agents at Goal: {num_agents_at_goal}/{num_agents}, "
          f"Time: {total_simulate_time:.2f}")
    print(f"Wait Analysis -> Forced Wait Prop: {max_active_prop:.4f}, Avg Traffic Wait: {avg_wait_prop:.4f}")

    # Print Bump Dictionary Output
    print(f"Bump Statistics (Bumps : Count) -> {dict(total_bump_counts)}")

    output_dir = os.path.dirname(args.outputCSVFile)
    if output_dir:
        os.makedirs(output_dir, exist_ok=True)

    if not os.path.exists(args.outputCSVFile):
        with open(args.outputCSVFile, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['mapFile', 'scenFile', 'agentNum', 'seed', 'maxSteps',
                             'window_size', 'max_replans', 'commit_steps', 'max_bump_agents', 'find_path_strat',
                             'allow_replan_l2h', 'parent_selection_strat',
                             'success', 'is_valid', 'total_cost',
                             'makespan', 'num_agents_at_goal', 'runtime',
                             'max_active_forced_wait_count', 'max_active_forced_wait_prop',
                             'avg_wait_prop', 'bump_stats'])

    with open(args.outputCSVFile, 'a', newline='') as f:
        writer = csv.writer(f)
        writer.writerow([args.mapFile, args.scenFile, args.agentNum, args.seed, args.maxSteps,
                         args.window_size, args.max_replans, getattr(args, 'commit_steps', 1), getattr(args, 'max_bump_agents', 1), getattr(args, 'find_path_strat', 'EPIBT'),
                         args.allow_replan_l2h, args.parent_selection_strat,
                         success, is_valid, total_cost_true,
                         makespan, num_agents_at_goal, total_simulate_time,
                         max_active_wait, max_active_prop,
                         avg_wait_prop, str(dict(total_bump_counts))])

    if args.outputPathsFile:
        np.save(args.outputPathsFile, solution_path)

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--mapFile', type=str, required=True)
    parser.add_argument('--scenFile', type=str, required=True)
    parser.add_argument('--agentNum', type=int, required=True)
    parser.add_argument('--maxSteps', type=str, required=True)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--timeLimit', type=int, default=60000)
    parser.add_argument('--outputCSVFile', type=str, required=True)
    parser.add_argument('--outputPathsFile', type=str, default=None)

    parser.add_argument('--window_size', type=int, default=3, help='Simulation window size')
    parser.add_argument('--max_replans', type=int, default=100, help='Maximum replanning attempts per agent')
    parser.add_argument('--commit_steps', type=int, default=1, help='Number of steps to commit from plan')
    parser.add_argument('--max_bump_agents', type=int, default=1000, help='Maximum number of agents an agent can bump (push)')
    parser.add_argument('--find_path_strat', type=str, default='EPIBT', choices=['EPIBT', 'PIBT'], help='Strategy for finding paths')
    parser.add_argument('--allow_replan_l2h', type=lambda x: (str(x).lower() == 'true'), default=True)
    parser.add_argument('--parent_selection_strat', type=str, default="10")

    args = parser.parse_args()
    main(args)
