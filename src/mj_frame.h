#ifndef GODOT_MUJOCO_MJ_FRAME_H
#define GODOT_MUJOCO_MJ_FRAME_H

#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/quaternion.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>

// MuJoCo (Z-up) <-> Godot (Y-up) frame helpers shared by MjWorld and MjVisual.
//
// The conversion is the proper rotation (x, y, z) -> (x, z, -y), i.e. -90
// degrees about X, applied as a full change of coordinates: positions and
// directions are rotated, and orientations are conjugated by it. An identity
// MuJoCo pose therefore stays an identity Godot pose, and a body's local +Z
// (MuJoCo "up") becomes its local +Y in Godot. Every helper takes `y_up`;
// when false it only repacks the raw MuJoCo values.
namespace gmj {

template <typename T>
inline godot::Vector3 vec(const T *v, bool y_up) {
	return y_up ? godot::Vector3((float)v[0], (float)v[2], -(float)v[1])
	            : godot::Vector3((float)v[0], (float)v[1], (float)v[2]);
}

inline godot::Vector3 to_godot(const godot::Vector3 &v, bool y_up) {
	return y_up ? godot::Vector3(v.x, v.z, -v.y) : v;
}

inline godot::Vector3 to_mujoco(const godot::Vector3 &v, bool y_up) {
	return y_up ? godot::Vector3(v.x, -v.z, v.y) : v;
}

// MuJoCo quaternions are (w, x, y, z); Godot's are (x, y, z, w). Conjugating a
// rotation by the frame change rotates its axis and keeps its angle.
template <typename T>
inline godot::Quaternion quat(const T *q, bool y_up) {
	return y_up ? godot::Quaternion((float)q[1], (float)q[3], -(float)q[2], (float)q[0])
	            : godot::Quaternion((float)q[1], (float)q[2], (float)q[3], (float)q[0]);
}

// Row-major 3x3 rotation matrix (mjData xmat layout).
template <typename T>
inline godot::Basis basis(const T *m, bool y_up) {
	if (!y_up) {
		return godot::Basis((float)m[0], (float)m[1], (float)m[2], (float)m[3], (float)m[4], (float)m[5],
		                    (float)m[6], (float)m[7], (float)m[8]);
	}
	// B' = C B C^T with C the frame change: swap the y/z rows and columns and
	// negate the terms that cross the flipped axis.
	return godot::Basis((float)m[0], (float)m[2], -(float)m[1], (float)m[6], (float)m[8], -(float)m[7],
	                    -(float)m[3], -(float)m[5], (float)m[4]);
}

template <typename T>
inline godot::Transform3D xform(const T *pos, const T *q, bool y_up) {
	return godot::Transform3D(godot::Basis(quat(q, y_up)), vec(pos, y_up));
}

template <typename T>
inline godot::Transform3D xform_mat(const T *pos, const T *mat, bool y_up) {
	return godot::Transform3D(basis(mat, y_up), vec(pos, y_up));
}

} // namespace gmj

#endif // GODOT_MUJOCO_MJ_FRAME_H
