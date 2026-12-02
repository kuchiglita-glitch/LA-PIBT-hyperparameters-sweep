#include <environment/state.hpp>

#include <type_traits>

namespace lamapf {
static_assert(std::is_trivially_copyable<State>::value, "State must stay a POD");
static_assert(sizeof(State) == 8, "unexpected State layout");
}// namespace lamapf
