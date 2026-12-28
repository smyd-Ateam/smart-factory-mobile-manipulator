"""팀 로봇 SDF에서 plugin/sensor를 빼고, 부품과 카메라 2대를 넣은 렌더링 월드를 만든다."""
import math
import sys
import xml.etree.ElementTree as ET

src, out_model, out_world = sys.argv[1:4]
tree = ET.parse(src)
root = tree.getroot()
model = root.find('model')
for parent in list(model.iter()):
    for child in list(parent):
        if child.tag in ('plugin', 'sensor'):
            parent.remove(child)
model.set('name', 'mm_robot')
st = ET.SubElement(model, 'static')
st.text = 'true'
tree.write(out_model)


def look(eye, target):
    dx, dy, dz = (t - e for t, e in zip(target, eye))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    return f'{eye[0]} {eye[1]} {eye[2]} 0 {pitch:.4f} {yaw:.4f}'


def cam(name, eye, target, w, h, fov):
    return f'''
    <model name="{name}_rig"><static>true</static><pose>{look(eye, target)}</pose>
      <link name="l"><sensor name="{name}" type="camera"><topic>{name}</topic>
        <update_rate>2</update_rate><always_on>1</always_on>
        <camera><horizontal_fov>{fov}</horizontal_fov><image><width>{w}</width><height>{h}</height></image>
        <clip><near>0.02</near><far>20</far></clip></camera></sensor></link></model>'''


parts = [('block', 0.42, 0.11), ('pin', 0.42, 0.04), ('hex_nut', 0.42, -0.03), ('bolt', 0.42, -0.10)]
inc = ''.join(f'<include><uri>model://{n}</uri><name>{n}</name><pose>{x} {y} 0 0 0 0</pose></include>'
              for n, x, y in parts)
world = f'''<?xml version="1.0"?>
<sdf version="1.8"><world name="render">
  <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
    <render_engine>ogre2</render_engine></plugin>
  <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
  <scene><ambient>0.55 0.55 0.55 1</ambient><background>0.96 0.96 0.96 1</background><grid>false</grid></scene>
  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -0.9</direction></light>
  <light type="directional" name="fill"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.35 0.35 0.35 1</diffuse><specular>0 0 0 1</specular><direction>0.5 -0.6 -0.5</direction></light>
  <model name="ground"><static>true</static><link name="l"><visual name="v"><geometry><plane><normal>0 0 1</normal>
    <size>20 20</size></plane></geometry><material><ambient>0.86 0.86 0.84 1</ambient><diffuse>0.86 0.86 0.84 1</diffuse>
    </material></visual></link></model>
  <include><uri>file://{out_model}</uri><name>mm_robot</name><pose>0 0 0 0 0 0</pose></include>
  {inc}
  {cam('hero', (1.12, 0.92, 0.72), (0.17, 0.0, 0.24), 1600, 1100, 0.80)}
  {cam('parts', (0.72, 0.0, 0.17), (0.42, 0.005, 0.02), 1400, 800, 0.95)}
</world></sdf>'''
open(out_world, 'w').write(world)
print('ok')


