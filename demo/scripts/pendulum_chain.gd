class_name PendulumChain
extends RefCounted

# Builds the MJCF for a planar pendulum chain of `links` rods hanging from a
# fixed pivot, and carries a running state over to a longer chain. Used by the
# chaos pendulum demo, which adds a link every few seconds.

const LINK_LENGTH := 0.4
const PIVOT_HEIGHT := 2.9
const MAX_LINKS := 8

# One colour per link, walking around the hue wheel.
static func link_color(index: int) -> Color:
	return Color.from_hsv(fmod(0.58 + 0.11 * index, 1.0), 0.6, 0.95)

static func build_xml(links: int) -> String:
	links = clampi(links, 1, MAX_LINKS)
	var open := ""
	var close := ""
	for i in range(links):
		var c := link_color(i)
		var pos := "0 0 %.3f" % PIVOT_HEIGHT if i == 0 else "0 0 %.3f" % -LINK_LENGTH
		open += "<body name=\"link%d\" pos=\"%s\">\n" % [i, pos]
		open += "<joint name=\"hinge%d\" type=\"hinge\" axis=\"0 1 0\"/>\n" % i
		open += "<geom name=\"rod%d\" type=\"capsule\" fromto=\"0 0 0 0 0 %.3f\" size=\"0.04\" rgba=\"%.3f %.3f %.3f 1\"/>\n" % [
			i, -LINK_LENGTH, c.r, c.g, c.b]
		open += "<geom name=\"hub%d\" type=\"sphere\" size=\"0.058\" material=\"hub\" density=\"0\"/>\n" % i
		if i == links - 1:
			open += "<geom name=\"tip\" type=\"sphere\" pos=\"0 0 %.3f\" size=\"0.08\" material=\"tip\" density=\"0\"/>\n" % -LINK_LENGTH
		close += "</body>\n"
	# The links swing in one plane and pass through each other, as an ideal
	# planar pendulum does, so nothing collides (contype/conaffinity 0).
	return """<mujoco model="pendulum_chain">
  <option timestep="0.002" gravity="0 0 -9.81" integrator="RK4"/>
  <default>
    <geom contype="0" conaffinity="0" density="1000"/>
  </default>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.25 0.3 0.36" rgb2="0.34 0.4 0.47"
             width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="1 1" texuniform="true" reflectance="0"/>
    <material name="hub" rgba="0.92 0.93 0.96 1" specular="0.8" shininess="0.8"/>
    <material name="tip" rgba="1 0.35 0.3 1" emission="0.6"/>
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="6 6 0.1" material="grid"/>
%s%s  </worldbody>
</mujoco>
""" % [open, close]

# Loads a chain of `links` rods into `world`. With `keep_state`, the joints the
# old and new chains share keep their angles and velocities; an added link
# starts straight in line with the one above it and moving with it (relative
# angle and velocity 0), so the chain does not jump when it grows.
static func load_chain(world: MjWorld, links: int, keep_state := false) -> bool:
	var old_q := PackedFloat64Array()
	var old_v := PackedFloat64Array()
	if keep_state and world.is_ready():
		old_q = world.get_qpos()
		old_v = world.get_qvel()
	if not world.load_model_from_string(build_xml(links), "pendulum_chain.xml"):
		return false
	if not old_q.is_empty():
		var q := world.get_qpos()
		var v := world.get_qvel()
		for i in range(mini(old_q.size(), q.size())):
			q[i] = old_q[i]
			v[i] = old_v[i]
		world.set_qpos(q)
		world.set_qvel(v)
		world.forward()
	return true
