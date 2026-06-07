#pragma once

#ifdef _WIN32
#  ifdef SOFA_BRIDGE_BACKEND_BUILD
#    define SOFA_BRIDGE_API __declspec(dllexport)
#  else
#    define SOFA_BRIDGE_API __declspec(dllimport)
#  endif
#else
#  define SOFA_BRIDGE_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef void* SofaBridgeHandle;

SOFA_BRIDGE_API SofaBridgeHandle sofa_bridge_create(const char* sofa_prefix);
SOFA_BRIDGE_API void sofa_bridge_destroy(SofaBridgeHandle handle);

SOFA_BRIDGE_API int sofa_bridge_load_scene(SofaBridgeHandle handle, const char* scene_path);
SOFA_BRIDGE_API int sofa_bridge_step(SofaBridgeHandle handle, int steps);

SOFA_BRIDGE_API double sofa_bridge_get_time(SofaBridgeHandle handle);
SOFA_BRIDGE_API int sofa_bridge_set_dt(SofaBridgeHandle handle, double dt);
SOFA_BRIDGE_API double sofa_bridge_get_dt(SofaBridgeHandle handle);
SOFA_BRIDGE_API int sofa_bridge_set_gravity(SofaBridgeHandle handle, double x, double y, double z);
SOFA_BRIDGE_API int sofa_bridge_get_gravity(SofaBridgeHandle handle, double* x, double* y, double* z);
SOFA_BRIDGE_API int sofa_bridge_get_mechanical_size(SofaBridgeHandle handle);
SOFA_BRIDGE_API int sofa_bridge_get_mechanical_position(
    SofaBridgeHandle handle,
    int index,
    double* x,
    double* y,
    double* z);
SOFA_BRIDGE_API int sofa_bridge_set_mechanical_position(
    SofaBridgeHandle handle,
    int index,
    double x,
    double y,
    double z);
SOFA_BRIDGE_API int sofa_bridge_set_mechanical_pose(
    SofaBridgeHandle handle,
    int index,
    double x,
    double y,
    double z,
    double qw,
    double qx,
    double qy,
    double qz);
SOFA_BRIDGE_API int sofa_bridge_set_named_mechanical_pose(
    SofaBridgeHandle handle,
    const char* state_name,
    int index,
    double x,
    double y,
    double z,
    double qw,
    double qx,
    double qy,
    double qz);
SOFA_BRIDGE_API int sofa_bridge_set_mechanical_positions(
    SofaBridgeHandle handle,
    const int* indices,
    const double* positions,
    int count);
SOFA_BRIDGE_API int sofa_bridge_get_mechanical_positions(
    SofaBridgeHandle handle,
    double* positions,
    int double_capacity);
SOFA_BRIDGE_API int sofa_bridge_get_curve_point_count(SofaBridgeHandle handle);
SOFA_BRIDGE_API int sofa_bridge_get_curve_points(
    SofaBridgeHandle handle,
    double* positions,
    int double_capacity);
SOFA_BRIDGE_API int sofa_bridge_get_surface_triangle_count(SofaBridgeHandle handle);
SOFA_BRIDGE_API int sofa_bridge_get_surface_triangles(
    SofaBridgeHandle handle,
    int* indices,
    int index_capacity);
SOFA_BRIDGE_API int sofa_bridge_set_contact_proxy(
    SofaBridgeHandle handle,
    double x,
    double y,
    double z,
    double radius,
    double stiffness);
SOFA_BRIDGE_API int sofa_bridge_set_contact_proxies(
    SofaBridgeHandle handle,
    const double* positions,
    int count,
    double radius,
    double stiffness);
/** Two gripper links: \p pose7 is count * 7 values (x,y,z, qw,qx,qy,qz) per link, world frame.
 *  Mesh scenes: ContactProxy/LeftFinger/state and .../RightFinger/state (OBJ rest pose in link frame).
 *  \p probe_radius is used for coarse contact-feedback pooling (SOFA still uses mesh collision).
 */
SOFA_BRIDGE_API int sofa_bridge_set_contact_proxy_poses(
    SofaBridgeHandle handle,
    const double* pose7,
    int count,
    double probe_radius,
    double stiffness);
SOFA_BRIDGE_API int sofa_bridge_get_contact_proxy(
    SofaBridgeHandle handle,
    double* x,
    double* y,
    double* z,
    double* radius,
    double* stiffness);
SOFA_BRIDGE_API int sofa_bridge_get_contact_feedback(
    SofaBridgeHandle handle,
    int* active,
    int* count,
    double* force_norm,
    double* max_penetration,
    double* closest_x,
    double* closest_y,
    double* closest_z);

SOFA_BRIDGE_API const char* sofa_bridge_get_last_error(SofaBridgeHandle handle);

#ifdef __cplusplus
}
#endif
