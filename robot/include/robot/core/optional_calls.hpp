#ifndef ROBOT_CORE_OPTIONAL_CALLS_HPP_
#define ROBOT_CORE_OPTIONAL_CALLS_HPP_

// No dependencies: also used by the ROS 2 hardware nodes, which link only their own hardware library.

#include <cstdint>
#include <type_traits>
#include <utility>

namespace robot_io {

// ---------------------------------------------------------------------------------------------------------------------
// Optional library calls. The hardware libraries differ between branches (a generation branch may add a link-fault
// check or a pad-lost flag before it reaches main), so these call the method when it exists and fall back otherwise.

namespace detail {

template <typename T, typename = void>
struct has_comm_fault : std::false_type {};
template <typename T>
struct has_comm_fault<T, std::void_t<decltype(std::declval<const T&>().comm_fault())>> : std::true_type {};

template <typename T, typename = void>
struct has_connected : std::false_type {};
template <typename T>
struct has_connected<T, std::void_t<decltype(std::declval<const T&>().connected())>> : std::true_type {};

template <typename T, typename = void>
struct has_no_rotation_update : std::false_type {};
template <typename T>
struct has_no_rotation_update<T, std::void_t<decltype(std::declval<T&>().no_rotation_update(uint16_t{}))>>
    : std::true_type {};

} // namespace detail

template <typename T>
bool comm_fault_of(const T& manager) {
    if constexpr (detail::has_comm_fault<T>::value) {
        return manager.comm_fault();
    } else {
        (void)manager;
        return false;
    }
}

template <typename T>
bool connected_of(const T& joy) {
    if constexpr (detail::has_connected<T>::value) {
        return joy.connected();
    } else {
        (void)joy;
        return true;
    }
}

template <typename T>
bool no_rotation_update_of(T& imu, uint16_t seconds) {
    if constexpr (detail::has_no_rotation_update<T>::value) {
        return imu.no_rotation_update(seconds);
    } else {
        (void)imu;
        (void)seconds;
        return false;
    }
}

} // namespace robot_io

#endif // ROBOT_CORE_OPTIONAL_CALLS_HPP_
