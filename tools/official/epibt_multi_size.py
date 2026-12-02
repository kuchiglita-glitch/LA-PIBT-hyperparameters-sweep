"""Run the large-agent, multi-size EPIBT baseline.

Each agent is represented by a top-left anchor plus a square footprint. The
solver generates candidates on size-specific inflated maps and reserves every
occupied footprint cell while recursively pushing colliding agents.
"""

import os
import argparse
import numpy as np
import csv
from collections import defaultdict, deque
from tqdm import tqdm
import time
import itertools
import random
import pdb


def get_sorted_operations(agent_idx, start_loc, goal_loc, window_size, inflated_map, bd):
    """
    Generate candidate window paths on the agent's inflated configuration map.
    """
    heuristic_map = bd[agent_idx]
    H, W = inflated_map.shape
    start_pos = tuple(start_loc)
    goal_pos = tuple(goal_loc)

    directions = [(0, 1), (1, 0), (-1, 0), (0, -1), (0,0)]

    queue = deque([(start_pos, [start_pos])])

    found_paths = []
    max_paths = 625

    while queue and len(found_paths) < max_paths:
        current_pos, path = queue.popleft()

        if len(path) == window_size + 1:
            found_paths.append(path)
            continue

        for dr, dc in directions:
            next_r, next_c = current_pos[0] + dr, current_pos[1] + dc

            if not (0 <= next_r < H and 0 <= next_c < W):
                continue

            if inflated_map[next_r, next_c] == 1:
                continue

            queue.append(((next_r, next_c), path + [(next_r, next_c)]))

    def get_path_score(path_tuple):
        final_node = path_tuple[-1]
        final_dist = heuristic_map[final_node[0], final_node[1]]
        if final_dist == -1: final_dist = float('inf')

        leaves_goal_penalty = 0
        if start_pos == goal_pos:
            for loc in path_tuple:
                if loc != goal_pos:
                    leaves_goal_penalty = 1
                    break

        # Primary: Dist, Secondary: Goal Deviation, Tertiary: Random
        return (final_dist, leaves_goal_penalty, random.random())

    found_paths.sort(key=get_path_score)

    # Remove start position to return operations
    operations = [p[1:] for p in found_paths]
    return operations


def parse_map_file(map_file):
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
    """Creates a configuration space map for a specific agent size."""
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
    """Returns list of (row, col) tuples occupied by an agent."""
    cells = []
    for i in range(agent_size):
        for j in range(agent_size):
            cells.append((r + i, c + j))
    return cells

def parse_scene(scen_file):
    """Parses scene file with optional 10th column for size."""
    start_locations = []
    goal_locations = []
    agent_sizes = []
    with open(scen_file, 'r') as f:
        for line in f:
            line = line.strip()
            if line.startswith('version') or not line:
                continue
            tokens = line.split('\t')
            if len(tokens) < 9: tokens = line.split()
            if len(tokens) >= 9:
                # MovingAI stores x,y; solver arrays use row,col anchors.
                start_locations.append((int(tokens[5]), int(tokens[4])))
                goal_locations.append((int(tokens[7]), int(tokens[6])))
                if len(tokens) >= 10:
                    try: agent_sizes.append(int(tokens[9]))
                    except ValueError: agent_sizes.append(1)
                else:
                    agent_sizes.append(1)
    return np.array(start_locations, dtype=int), np.array(goal_locations, dtype=int), agent_sizes

def compute_distances_bfs(inflated_map, goal_pos):
    """Computes BFS on INFLATED map."""
    H, W = inflated_map.shape
    distances = np.full((H, W), -1, dtype=int)
    if inflated_map[goal_pos[0], goal_pos[1]] == 1:
        return distances
    queue = deque([(goal_pos[0], goal_pos[1], 0)])
    distances[goal_pos[0], goal_pos[1]] = 0
    directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    visited = set([(goal_pos[0], goal_pos[1])])

    while queue:
        r, c, dist = queue.popleft()
        for dr, dc in directions:
            nr, nc = r + dr, c + dc
            if (0 <= nr < H and 0 <= nc < W and
                inflated_map[nr, nc] == 0 and
                (nr,nc) not in visited):
                distances[nr, nc] = dist + 1
                visited.add((nr,nc))
                queue.append((nr, nc, dist + 1))
    return distances

def getCosts(solution_path, goal_locs):
    """Return flowtime, non-resting cost, final goal count, and makespan."""
    if len(solution_path) == 0: return 0, 0, 0, 0
    at_goal = np.all(np.equal(solution_path, np.expand_dims(goal_locs, 0)), axis=2)
    not_at_goal = 1 - at_goal
    last_timestep_at_goal = len(at_goal) - np.argmax(not_at_goal[::-1], axis=0)
    last_timestep_at_goal = np.minimum(last_timestep_at_goal, len(at_goal)-1)
    total_cost_true = last_timestep_at_goal.sum()
    resting_at_goal = np.logical_and(at_goal[:-1], at_goal[1:])
    total_cost_not_resting = (1 - resting_at_goal).sum()
    num_agents_at_goal = np.sum(at_goal[-1])
    makespan = np.max(last_timestep_at_goal) if len(last_timestep_at_goal) > 0 else 0
    return total_cost_true, total_cost_not_resting, num_agents_at_goal, makespan

def verify_solution(solution_path, agent_sizes_list):
    """Verifies paths by checking both vertex and edge (swap) conflicts for any size."""
    if len(solution_path) == 0: return True, "Empty path"
    T, N, _ = solution_path.shape

    for t in range(T):
        occupied_pos = {}
        for i in range(N):
            for cell in get_footprint_cells(*solution_path[t, i], agent_sizes_list[i]):
                if cell in occupied_pos:
                    return False, f"Vertex Collision t={t}: Agent {i} and {occupied_pos[cell]} at {cell}"
                else:
                    occupied_pos[cell] = i

        if t < T - 1:
            for i in range(N):
                my_old_footprint = set(get_footprint_cells(*solution_path[t, i], agent_sizes_list[i]))
                my_new_footprint = set(get_footprint_cells(*solution_path[t+1, i], agent_sizes_list[i]))

                for j in range(i + 1, N):
                    other_old_footprint = set(get_footprint_cells(*solution_path[t, j], agent_sizes_list[j]))
                    other_new_footprint = set(get_footprint_cells(*solution_path[t+1, j], agent_sizes_list[j]))

                    if (my_new_footprint & other_old_footprint) and (my_old_footprint & other_new_footprint):
                        return False, f"Edge Collision t={t}->{t+1}: Agent {i} and {j}"

    return True, "Valid"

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


def updatePriorities(prev_priorities, at_goal, epsilons):
    """Raise active agents and demote agents that are resting at goal."""
    agent_priorities = prev_priorities.copy()
    agent_priorities[~at_goal] += 1
    mask_arriving = at_goal & (prev_priorities > 1)
    agent_priorities[mask_arriving] = epsilons[mask_arriving]
    mask_staying = at_goal & (prev_priorities < 1)
    agent_priorities[mask_staying] -= 1
    return agent_priorities


def check_collisions_v2(path, agent_id, start_loc, reservations, current_locs, agent_sizes_list, log_file=None):
    """
    Checks if a proposed path collides with reservations using FOOTPRINTS.
    """
    colliding_agents = set()
    my_size = agent_sizes_list[agent_id]
    prev_loc = tuple(start_loc)

    for t, nxt in enumerate(path):
        abs_t = t + 1
        curr_footprint = get_footprint_cells(nxt[0], nxt[1], my_size)
        prev_footprint = get_footprint_cells(prev_loc[0], prev_loc[1], my_size)

        for cell in curr_footprint:
            key = (abs_t, cell[0], cell[1])
            if key in reservations:
                colliding_agents.add(reservations[key])

        res_agents = set()
        for cell in prev_footprint:
            ra = reservations.get((abs_t, cell[0], cell[1]))
            if ra is not None:
                res_agents.add(ra)

        for res_agent in res_agents:
            if res_agent != agent_id:
                is_swap = False

                # If checking t=1, we must look at current_locs for the other agent's t=0 footprint
                if abs_t == 1:
                    res_agent_start = current_locs[res_agent]
                    res_agent_prev_footprint = get_footprint_cells(res_agent_start[0], res_agent_start[1], agent_sizes_list[res_agent])
                    for cell in curr_footprint:
                        if cell in res_agent_prev_footprint:
                            is_swap = True
                            break
                # Otherwise, check the reservation table for the other agent's t-1 footprint
                else:
                    for cell in curr_footprint:
                        if reservations.get((abs_t - 1, cell[0], cell[1])) == res_agent:
                            is_swap = True
                            break

                if is_swap:
                    colliding_agents.add(res_agent)

        prev_loc = nxt

    if len(colliding_agents) == 0:
        return -1
    if len(colliding_agents) > 1:
        return -2
    return list(colliding_agents)[0]

def update_reservations(reservations, agent_id, path, agent_sizes_list, remove=False):
    """Add or remove every footprint cell for an agent's current window path."""
    my_size = agent_sizes_list[agent_id]
    for t, loc in enumerate(path):
        footprint = get_footprint_cells(loc[0], loc[1], my_size)
        for cell in footprint:
            key = (t + 1, cell[0], cell[1])
            if remove:
                if reservations.get(key) == agent_id:
                    del reservations[key]
            else:
                reservations[key] = agent_id

def epibt_recursive(k, p, inflated_maps_dict, bd, current_locs, goal_locs,
                    reservations, planned_paths, inherited_paths,
                    visited, hit,
                    revisit_limit, window_size,
                    start_time, time_limit, priorities, agent_sizes_list, log_file=None):
    """Try to plan agent k, recursively pushing one colliding footprint at a time."""

    if time.time() - start_time > time_limit: return False

    visited[k] += 1
    hit[k] = 1

    # Each size needs its own configuration-space map for legal anchors.
    my_size = agent_sizes_list[k]
    my_inflated_map = inflated_maps_dict[my_size]

    # Candidates are full window paths ordered by final heuristic distance.
    sorted_paths = get_sorted_operations(k, current_locs[k], goal_locs[k], window_size, my_inflated_map, bd)

    for i, op in enumerate(sorted_paths):
        # Check conflicts using Agent Sizes and current_locs for t=0 edge checks
        collider = check_collisions_v2(op, k, current_locs[k], reservations, current_locs, agent_sizes_list, log_file)

        if collider == -1:
            update_reservations(reservations, k, op, agent_sizes_list, remove=False)
            planned_paths[k] = op
            hit[k] = 0
            return True

        if collider == -2:
            continue

        l = collider
        p_l = priorities[l]

        # Only push agents that are not already in this recursion branch, have not
        # exceeded the revisit limit, and do not outrank the original caller.
        if hit[l] == 1 or visited[l] >= revisit_limit or p_l > p:
            continue

        prev_path_l = planned_paths[l]
        update_reservations(reservations, l, prev_path_l, agent_sizes_list, remove=True)

        update_reservations(reservations, k, op, agent_sizes_list, remove=False)
        planned_paths[k] = op

        if epibt_recursive(l, p, inflated_maps_dict, bd, current_locs, goal_locs,
                           reservations, planned_paths, inherited_paths,
                           visited, hit, revisit_limit, window_size,
                           start_time, time_limit, priorities, agent_sizes_list, log_file=log_file):
            hit[k] = 0
            return True

        # Backtrack: remove k's failed path and restore the collider's old path.
        update_reservations(reservations, k, op, agent_sizes_list, remove=True)
        update_reservations(reservations, l, prev_path_l, agent_sizes_list, remove=False)
        planned_paths[l] = prev_path_l
        visited[k] += 1

    hit[k] = 0
    return False

def simulate(grid_map, inflated_maps_dict, bd, start_locations, goal_locations, max_steps, args, agent_sizes_list, log_file=None):
    """Run multi-size EPIBT one committed step at a time."""
    num_agents = len(start_locations)
    cur_locs = start_locations.copy()
    agent_epsilons = np.random.rand(num_agents)

    # Start with distance-to-go plus epsilon so priority ties are seed-controlled.
    base_priorities = np.array([bd[i, start_locations[i,0], start_locations[i,1]]
                           for i in range(num_agents)], dtype=float)
    priorities = base_priorities + agent_epsilons

    solution_path = [cur_locs.copy()]

    # Inherited paths are the previous window shifted left; initially every agent waits.
    prev_paths = {}
    for i in range(num_agents):
        prev_paths[i] = [tuple(cur_locs[i])] * args.window_size

    start_time = time.time()
    success = False

    max_revisit_overflow_count = 0
    max_revisit_overflow_prop = 0.0
    agent_ids = np.arange(num_agents)

    for step in tqdm(range(max_steps)):
        if time.time() - start_time > args.timeLimit: break

        at_goal = np.array([cur_locs[i][0]==goal_locations[i][0] and cur_locs[i][1]==goal_locations[i][1]
                             for i in range(num_agents)])
        num_active_agents = num_agents - np.sum(at_goal)

        if np.all(at_goal):
            success = True
            break

        priorities = updatePriorities(priorities, at_goal, agent_epsilons)
        agent_order = np.lexsort((agent_ids, -priorities))

        reservations = {}
        visited = np.zeros(num_agents, dtype=int)
        hit = np.zeros(num_agents, dtype=int)

        # Inheritance keeps the previous suffix collision-free by default.
        inherited_paths = [None] * num_agents
        for k in range(num_agents):
            old_path = prev_paths[k]
            new_inherited = old_path[1:] + [old_path[-1]]
            inherited_paths[k] = new_inherited

        planned_paths = list(inherited_paths)

        # Pre-reserve inherited paths so replanning respects everyone else's footprint.
        for k in range(num_agents):
            update_reservations(reservations, k, inherited_paths[k], agent_sizes_list, remove=False)

        # PLANNING
        for k in agent_order:
            if visited[k] > 0: continue

            # Remove only this agent's inherited path while it searches alternatives.
            current_plan = planned_paths[k]
            update_reservations(reservations, k, current_plan, agent_sizes_list, remove=True)

            success_build = epibt_recursive(k, priorities[k], inflated_maps_dict, bd, cur_locs, goal_locations,
                                            reservations, planned_paths, inherited_paths,
                                            visited, hit, args.revisitLimit, args.window_size,
                                            start_time, args.timeLimit, priorities, agent_sizes_list, log_file=log_file)

            if not success_build:
                # If search failed, keep the inherited path as a safe fallback.
                planned_paths[k] = inherited_paths[k]
                update_reservations(reservations, k, inherited_paths[k], agent_sizes_list, remove=False)

        # Revisit-limit stats count active agents that hit the recursion cap this step.
        step_revisit_overflow_count = 0
        for k in range(num_agents):
            if at_goal[k]: continue
            if visited[k] >= args.revisitLimit:
                step_revisit_overflow_count += 1

        if step_revisit_overflow_count > max_revisit_overflow_count:
            max_revisit_overflow_count = step_revisit_overflow_count

        current_prop = step_revisit_overflow_count / num_active_agents if num_active_agents > 0 else 0.0
        if current_prop > max_revisit_overflow_prop:
            max_revisit_overflow_prop = current_prop

        # EPIBT commits only the first move from each planned window.
        next_locs = cur_locs.copy()
        for k in range(num_agents):
            final_path = planned_paths[k]
            if final_path is None: final_path = [tuple(cur_locs[k])] * args.window_size
            next_locs[k] = np.array(final_path[0])
            prev_paths[k] = final_path

        cur_locs = next_locs
        solution_path.append(cur_locs.copy())

    solution_path = np.array(solution_path)
    cost, cost_nr, goal_cnt, makespan = getCosts(solution_path, goal_locations)
    return solution_path, cost, makespan, goal_cnt, success, max_revisit_overflow_count, max_revisit_overflow_prop

def main(args):
    """Load inputs, build size-specific heuristics, run EPIBT, and append CSV output."""
    np.random.seed(args.seed)
    random.seed(args.seed)

    if not os.path.exists(args.mapFile):
        raise FileNotFoundError(f"Map {args.mapFile} not found.")
    if not os.path.exists(args.scenFile):
        raise FileNotFoundError(f"Scen {args.scenFile} not found.")

    grid_map = parse_map_file(args.mapFile)
    start_locs, goal_locs, all_agent_sizes = parse_scene(args.scenFile)

    if start_locs.shape[0] < args.agentNum:
        raise ValueError("Not enough agents in scen file")

    start_locs = start_locs[:args.agentNum]
    goal_locs = goal_locs[:args.agentNum]
    agent_sizes_list = all_agent_sizes[:args.agentNum]

    unique_sizes = set(agent_sizes_list)

    print(f"Loaded map: {grid_map.shape}")
    print(f"Agent Sizes: {dict(zip(*np.unique(agent_sizes_list, return_counts=True)))}")

    inflated_maps_dict = {}
    for size in unique_sizes:
        print(f"Inflating map for size {size}...")
        inflated_maps_dict[size] = inflate_map(grid_map, size)

    heuristic_file = f"heuristics/{os.path.basename(args.mapFile).replace('.map','')}_mixed_heuristics.npz"
    heuristics_cache = {}
    if os.path.exists(heuristic_file):
        try:
            with np.load(heuristic_file, allow_pickle=True) as f: heuristics_cache = dict(f)
        except: pass

    print("Computing distances...")
    bd_list = []
    updated = False
    for i in range(args.agentNum):
        key = f"{goal_locs[i][0]}_{goal_locs[i][1]}_size{agent_sizes_list[i]}"
        if key in heuristics_cache:
            bd_list.append(heuristics_cache[key])
        else:
            # Cache by goal and size because reachability depends on the inflated map.
            d = compute_distances_bfs(inflated_maps_dict[agent_sizes_list[i]], goal_locs[i])
            bd_list.append(d)
            heuristics_cache[key] = d
            updated = True

    if updated:
        os.makedirs("heuristics", exist_ok=True)
        np.savez_compressed(heuristic_file, **heuristics_cache)
    bd = np.array(bd_list)

    if args.maxSteps.endswith('x'):
        # "2x" means a multiplier of the longest valid single-agent shortest path.
        valid_dists = [bd[i, start_locs[i,0], start_locs[i,1]] for i in range(args.agentNum)]
        valid_dists = [d for d in valid_dists if d != -1]
        longest = max(valid_dists) if valid_dists else 0
        multiplier = int(args.maxSteps[:-1])
        max_steps = multiplier * longest if longest > 0 else multiplier * 200
    else:
        max_steps = int(args.maxSteps)

    log_file = None
    if args.logFile:
        log_file = open(args.logFile, 'w')

    start_t = time.time()

    path, cost, makespan, at_goal, success, max_revisit, max_revisit_prop = simulate(
        grid_map, inflated_maps_dict, bd, start_locs, goal_locs, max_steps, args, agent_sizes_list, log_file=log_file
    )
    runtime = time.time() - start_t

    if log_file: log_file.close()

    avg_wait_prop = compute_wait_usage(path, goal_locs)
    valid, msg = verify_solution(path, agent_sizes_list)

    print(f"Result: Success={success}, Valid={valid} ({msg})")
    print(f"Agents at Goal: {at_goal} / {args.agentNum}")
    print(f"Cost: {cost}, Makespan: {makespan}, Runtime: {runtime:.4f}s")

    output_dir = os.path.dirname(args.outputCSVFile)
    if output_dir: os.makedirs(output_dir, exist_ok=True)

    # Append-only logging lets the batch runner resume from partially completed CSVs.
    file_exists = os.path.isfile(args.outputCSVFile)
    with open(args.outputCSVFile, 'a', newline='') as f:
        writer = csv.writer(f)
        if not file_exists:
            writer.writerow(['mapFile','scenFile','agentNum','seed','window_size','revisitLimit',
                             'success','valid','agents_at_goal','cost','makespan','runtime',
                             'max_revisit_overflow_count', 'max_revisit_overflow_prop', 'avg_wait_prop'])
        writer.writerow([args.mapFile, args.scenFile, args.agentNum, args.seed, args.window_size, args.revisitLimit,
                         success, valid, at_goal, cost, makespan, runtime,
                         max_revisit, max_revisit_prop, avg_wait_prop])

    if args.outputPathsFile:
        np.save(args.outputPathsFile, path)

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--mapFile', type=str, required=True)
    parser.add_argument('--scenFile', type=str, required=True)
    parser.add_argument('--agentNum', type=int, required=True)
    parser.add_argument('--maxSteps', type=str, default="10x")
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--timeLimit', type=int, default=300)
    parser.add_argument('--outputCSVFile', type=str, required=True)
    parser.add_argument('--outputPathsFile', type=str, default="EPIBTEMPTY.npy")
    parser.add_argument('--logFile', type=str, default=None)

    parser.add_argument('--window_size', type=int, default=3)
    parser.add_argument('--revisitLimit', type=int, default=100)

    args = parser.parse_args()
    main(args)
