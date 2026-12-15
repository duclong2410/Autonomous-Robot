#!/usr/bin/env python3
"""Generate physical SDF models for TR and BR robots (Red and Blue) from config/robots.yaml."""

from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parent.parent


def box_inertia(mass: float, sx: float, sy: float, sz: float) -> str:
    ixx = mass * (sy * sy + sz * sz) / 12.0
    iyy = mass * (sx * sx + sz * sz) / 12.0
    izz = mass * (sx * sx + sy * sy) / 12.0
    return f"<mass>{mass:.5f}</mass><inertia><ixx>{ixx:.5f}</ixx><iyy>{iyy:.5f}</iyy><izz>{izz:.5f}</izz></inertia>"


def cyl_inertia(mass: float, r: float, l: float) -> str:
    ixx = mass * (3 * r * r + l * l) / 12.0
    izz = 0.5 * mass * r * r
    return f"<mass>{mass:.5f}</mass><inertia><ixx>{ixx:.5f}</ixx><iyy>{ixx:.5f}</iyy><izz>{izz:.5f}</izz></inertia>"


def sphere_inertia(mass: float, r: float) -> str:
    i = 0.4 * mass * r * r
    return f"<mass>{mass:.5f}</mass><inertia><ixx>{i:.5f}</ixx><iyy>{i:.5f}</iyy><izz>{i:.5f}</izz></inertia>"


def build_tr_sdf(team: str) -> str:
    ns = f"/{team}/tr"
    model_name = f"{team}_tr"
    body_rgb = "0.82 0.16 0.16 1" if team == "red" else "0.14 0.36 0.85 1"
    # Stowed dimensions: chassis 0.54 x 0.44 x 0.14 (z=0.05..0.19), wheels w=0.04 at y=+-0.23 -> width=0.50m
    # Mast top z=0.63m -> total stowed 0.60 x 0.52 x 0.64 m <= 0.70 x 0.70 x 0.70 m.
    # Total mass: 17.5 + 2*1.0 + 0.5 + 1.8 + 1.2 + 2*0.5 = 24.0 kg.
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="tr_robot_{team}">
    <link name="base_link">
      <pose>0 0 0.120 0 0 0</pose>
      <inertial>{box_inertia(17.5, 0.54, 0.42, 0.14)}</inertial>
      <collision name="chassis_col">
        <geometry><box><size>0.54 0.42 0.14</size></box></geometry>
      </collision>
      <visual name="chassis_vis">
        <geometry><box><size>0.54 0.42 0.14</size></box></geometry>
        <material><ambient>{body_rgb}</ambient><diffuse>{body_rgb}</diffuse></material>
      </visual>
      <!-- Passive rear support caster (+2mm) and front caster (+35mm) so front wheels carry load and clear ramp feet while preventing braking nose-dive -->
      <collision name="caster_rear_col">
        <pose>-0.22 0 -0.083 0 0 0</pose>
        <geometry><sphere><radius>0.035</radius></sphere></geometry>
        <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface>
      </collision>
      <collision name="caster_front_col">
        <pose>0.22 0 -0.050 0 0 0</pose>
        <geometry><sphere><radius>0.035</radius></sphere></geometry>
        <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface>
      </collision>
      <visual name="caster_rear_vis">
        <pose>-0.22 0 -0.083 0 0 0</pose>
        <geometry><sphere><radius>0.035</radius></sphere></geometry>
        <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
      </visual>
      <!-- Passive belly support sphere (+17mm clearance on flat floor) so TR clears Transfer crest without excessive pitch -->
      <collision name="caster_belly_col">
        <pose>-0.015 0 -0.068 0 0 0</pose>
        <geometry><sphere><radius>0.035</radius></sphere></geometry>
        <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface>
      </collision>
      <visual name="caster_belly_vis">
        <pose>-0.015 0 -0.068 0 0 0</pose>
        <geometry><sphere><radius>0.035</radius></sphere></geometry>
        <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
      </visual>
      <!-- Mast column (height 0.45m from z=0.19 to 0.64) -->
      <collision name="mast_col">
        <pose>-0.08 0 0.28 0 0 0</pose>
        <geometry><box><size>0.06 0.08 0.44</size></box></geometry>
      </collision>
      <visual name="mast_vis">
        <pose>-0.08 0 0.28 0 0 0</pose>
        <geometry><box><size>0.06 0.08 0.44</size></box></geometry>
        <material><ambient>0.25 0.25 0.28 1</ambient><diffuse>0.25 0.25 0.28 1</diffuse></material>
      </visual>
      <sensor name="imu_sensor" type="imu">
        <always_on>1</always_on>
        <update_rate>50</update_rate>
        <topic>{ns}/imu</topic>
      </sensor>
    </link>

    <link name="lidar_link">
      <pose>0.22 0 0.25 0 0 0</pose>
      <inertial>{cyl_inertia(0.25, 0.04, 0.05)}</inertial>
      <visual name="lidar_vis">
        <geometry><cylinder><radius>0.04</radius><length>0.05</length></cylinder></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <sensor name="gpu_lidar" type="gpu_lidar">
        <always_on>1</always_on>
        <update_rate>15</update_rate>
        <visualize>false</visualize>
        <topic>{ns}/scan</topic>
        <gz_frame_id>{model_name}/lidar_link</gz_frame_id>
        <lidar>
          <scan>
            <horizontal>
              <samples>360</samples>
              <resolution>1</resolution>
              <min_angle>-3.14159265</min_angle>
              <max_angle>3.14159265</max_angle>
            </horizontal>
          </scan>
          <range>
            <min>0.12</min>
            <max>12.0</max>
            <resolution>0.01</resolution>
          </range>
        </lidar>
      </sensor>
    </link>
    <joint name="lidar_fixed" type="fixed">
      <parent>base_link</parent><child>lidar_link</child>
    </joint>

    <!-- Driven wheels forward at x=+0.12, y=+-0.23, radius=0.08 -> bottom at z=0.00 (climbs ramps immediately) -->
    <link name="left_wheel">
      <pose>0.12 0.23 0.08 1.5707963 0 0</pose>
      <inertial>{cyl_inertia(1.0, 0.08, 0.04)}</inertial>
      <collision name="col">
        <geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry>
        <surface><friction><ode><mu>1.6</mu><mu2>1.6</mu2></ode></friction></surface>
      </collision>
      <visual name="vis">
        <geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry>
        <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="left_wheel_joint" type="revolute">
      <parent>base_link</parent><child>left_wheel</child>
      <axis><xyz expressed_in="__model__">0 1 0</xyz></axis>
    </joint>

    <link name="right_wheel">
      <pose>0.12 -0.23 0.08 1.5707963 0 0</pose>
      <inertial>{cyl_inertia(1.0, 0.08, 0.04)}</inertial>
      <collision name="col">
        <geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry>
        <surface><friction><ode><mu>1.6</mu><mu2>1.6</mu2></ode></friction></surface>
      </collision>
      <visual name="vis">
        <geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry>
        <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="right_wheel_joint" type="revolute">
      <parent>base_link</parent><child>right_wheel</child>
      <axis><xyz expressed_in="__model__">0 1 0</xyz></axis>
    </joint>

    <!-- Vertical lift carriage (0 .. 0.70m; active height <= 1.18m <= 1.20m ABU V1.1) -->
    <link name="lift_link">
      <pose>0.02 0 0.13 0 0 0</pose>
      <inertial>{box_inertia(1.8, 0.14, 0.18, 0.08)}</inertial>
      <visual name="vis">
        <geometry><box><size>0.14 0.18 0.08</size></box></geometry>
        <material><ambient>0.4 0.4 0.45 1</ambient><diffuse>0.4 0.4 0.45 1</diffuse></material>
      </visual>
    </link>
    <joint name="lift_joint" type="prismatic">
      <parent>base_link</parent><child>lift_link</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-0.03</lower><upper>0.60</upper><effort>250</effort><velocity>0.6</velocity></limit></axis>
    </joint>

    <!-- Camera on top of lift_link with tilt -->
    <link name="camera_link">
      <pose>0.14 0 0.44 0 0.12 0</pose>
      <inertial>{box_inertia(0.25, 0.05, 0.10, 0.05)}</inertial>
      <visual name="vis">
        <geometry><box><size>0.05 0.10 0.05</size></box></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <sensor name="rgbd_camera" type="rgbd_camera">
        <always_on>1</always_on>
        <update_rate>10</update_rate>
        <visualize>false</visualize>
        <topic>{ns}/rgbd</topic>
        <gz_frame_id>{model_name}/camera_link</gz_frame_id>
        <camera>
          <horizontal_fov>1.22</horizontal_fov>
          <image><width>320</width><height>240</height><format>R8G8B8</format></image>
          <clip><near>0.10</near><far>8.0</far></clip>
        </camera>
      </sensor>
    </link>
    <joint name="cam_tilt_joint" type="revolute">
      <parent>lift_link</parent><child>camera_link</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-0.7</lower><upper>0.7</upper><effort>20</effort><velocity>2.0</velocity></limit></axis>
    </joint>

    <!-- Horizontal extend arm (0 .. 0.45m) -->
    <link name="extend_link">
      <pose>0.16 0 0.13 0 0 0</pose>
      <inertial>{box_inertia(1.2, 0.22, 0.14, 0.05)}</inertial>
      <visual name="vis">
        <geometry><box><size>0.22 0.14 0.05</size></box></geometry>
        <material><ambient>0.6 0.6 0.65 1</ambient><diffuse>0.6 0.6 0.65 1</diffuse></material>
      </visual>
    </link>
    <joint name="extend_joint" type="prismatic">
      <parent>lift_link</parent><child>extend_link</child>
      <axis><xyz>1 0 0</xyz><limit><lower>0.0</lower><upper>0.45</upper><effort>150</effort><velocity>0.8</velocity></limit></axis>
    </joint>

    <!-- Wrist yaw joint around Z (+-90 deg aligns Sky Red/Blue face with BR pitch wrist) -->
    <link name="wrist_link">
      <pose>0.30 0 0.13 0 0 0</pose>
      <inertial>{cyl_inertia(0.15, 0.04, 0.06)}</inertial>
      <visual name="vis">
        <geometry><cylinder><radius>0.04</radius><length>0.06</length></cylinder></geometry>
        <material><ambient>0.3 0.3 0.35 1</ambient><diffuse>0.3 0.3 0.35 1</diffuse></material>
      </visual>
    </link>
    <joint name="wrist_roll_joint" type="revolute">
      <parent>extend_link</parent><child>wrist_link</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-3.2</lower><upper>3.2</upper><effort>80</effort><velocity>3.0</velocity></limit></axis>
    </joint>

    <!-- Parallel gripper jaws (narrow 14mm blade fits 40mm Storage column gaps cleanly) -->
    <link name="left_jaw">
      <pose>0.30 0.192 0.14 0 0 0</pose>
      <inertial>{box_inertia(0.35, 0.16, 0.014, 0.16)}</inertial>
      <collision name="col">
        <geometry><box><size>0.16 0.014 0.16</size></box></geometry>
        <surface>
          <friction><ode><mu>8.0</mu><mu2>8.0</mu2></ode></friction>
          <contact><ode><kp>10000</kp><kd>250</kd><min_depth>0.003</min_depth></ode></contact>
        </surface>
      </collision>
      <visual name="vis">
        <geometry><box><size>0.16 0.014 0.16</size></box></geometry>
        <material><ambient>0.85 0.65 0.15 1</ambient><diffuse>0.85 0.65 0.15 1</diffuse></material>
      </visual>
      <sensor name="left_jaw_contact" type="contact">
        <contact><collision>col</collision></contact>
      </sensor>
    </link>
    <joint name="left_jaw_joint" type="prismatic">
      <parent>wrist_link</parent><child>left_jaw</child>
      <axis><xyz>0 -1 0</xyz><limit><lower>-0.045</lower><upper>0.18</upper><effort>300</effort><velocity>0.5</velocity></limit></axis>
    </joint>

    <link name="right_jaw">
      <pose>0.30 -0.192 0.14 0 0 0</pose>
      <inertial>{box_inertia(0.35, 0.16, 0.014, 0.16)}</inertial>
      <collision name="col">
        <geometry><box><size>0.16 0.014 0.16</size></box></geometry>
        <surface>
          <friction><ode><mu>8.0</mu><mu2>8.0</mu2></ode></friction>
          <contact><ode><kp>10000</kp><kd>250</kd><min_depth>0.003</min_depth></ode></contact>
        </surface>
      </collision>
      <visual name="vis">
        <geometry><box><size>0.16 0.014 0.16</size></box></geometry>
        <material><ambient>0.85 0.65 0.15 1</ambient><diffuse>0.85 0.65 0.15 1</diffuse></material>
      </visual>
      <sensor name="right_jaw_contact" type="contact">
        <contact><collision>col</collision></contact>
      </sensor>
    </link>
    <joint name="right_jaw_joint" type="prismatic">
      <parent>wrist_link</parent><child>right_jaw</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-0.045</lower><upper>0.18</upper><effort>300</effort><velocity>0.5</velocity></limit></axis>
    </joint>

    <!-- Independent upper compliant jaw fingers clamping top stacked Earth block at its COM (z=0.50 -> +0.525 at pick) -->
    <link name="left_upper_jaw">
      <pose>0.30 0.192 0.50 0 0 0</pose>
      <inertial>{box_inertia(0.25, 0.16, 0.014, 0.16)}</inertial>
      <collision name="col">
        <geometry><box><size>0.16 0.014 0.16</size></box></geometry>
        <surface>
          <friction><ode><mu>8.0</mu><mu2>8.0</mu2></ode></friction>
          <contact><ode><kp>10000</kp><kd>250</kd><min_depth>0.003</min_depth></ode></contact>
        </surface>
      </collision>
      <visual name="vis">
        <geometry><box><size>0.16 0.014 0.16</size></box></geometry>
        <material><ambient>0.85 0.65 0.15 1</ambient><diffuse>0.85 0.65 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="left_upper_jaw_joint" type="prismatic">
      <parent>wrist_link</parent><child>left_upper_jaw</child>
      <axis><xyz>0 -1 0</xyz><limit><lower>-0.045</lower><upper>0.18</upper><effort>300</effort><velocity>0.5</velocity></limit></axis>
    </joint>

    <link name="right_upper_jaw">
      <pose>0.30 -0.192 0.50 0 0 0</pose>
      <inertial>{box_inertia(0.25, 0.16, 0.014, 0.16)}</inertial>
      <collision name="col">
        <geometry><box><size>0.16 0.014 0.16</size></box></geometry>
        <surface>
          <friction><ode><mu>8.0</mu><mu2>8.0</mu2></ode></friction>
          <contact><ode><kp>10000</kp><kd>250</kd><min_depth>0.003</min_depth></ode></contact>
        </surface>
      </collision>
      <visual name="vis">
        <geometry><box><size>0.16 0.014 0.16</size></box></geometry>
        <material><ambient>0.85 0.65 0.15 1</ambient><diffuse>0.85 0.65 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="right_upper_jaw_joint" type="prismatic">
      <parent>wrist_link</parent><child>right_upper_jaw</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-0.045</lower><upper>0.18</upper><effort>300</effort><velocity>0.5</velocity></limit></axis>
    </joint>

    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>left_wheel_joint</left_joint>
      <right_joint>right_wheel_joint</right_joint>
      <wheel_separation>0.46</wheel_separation>
      <wheel_radius>0.08</wheel_radius>
      <max_linear_acceleration>2.0</max_linear_acceleration>
      <max_angular_acceleration>4.0</max_angular_acceleration>
      <topic>{ns}/cmd_vel</topic>
      <odom_topic>{ns}/odom</odom_topic>
      <tf_topic>{ns}/tf</tf_topic>
      <frame_id>{model_name}/odom</frame_id>
      <child_frame_id>{model_name}/base_link</child_frame_id>
      <odom_publish_frequency>50</odom_publish_frequency>
    </plugin>

    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>{ns}/joint_states</topic>
    </plugin>

    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>lift_joint</joint_name><topic>{ns}/lift/cmd_pos</topic><p_gain>900</p_gain><i_gain>120</i_gain><d_gain>95</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>extend_joint</joint_name><topic>{ns}/extend/cmd_pos</topic><p_gain>220</p_gain><i_gain>10</i_gain><d_gain>32</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>wrist_roll_joint</joint_name><topic>{ns}/wrist_roll/cmd_pos</topic><p_gain>25</p_gain><i_gain>2</i_gain><d_gain>0.5</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>cam_tilt_joint</joint_name><topic>{ns}/cam_tilt/cmd_pos</topic><p_gain>0.40</p_gain><i_gain>0.02</i_gain><d_gain>0.015</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>left_jaw_joint</joint_name><topic>{ns}/left_jaw/cmd_pos</topic><p_gain>1200</p_gain><i_gain>100</i_gain><d_gain>25</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>right_jaw_joint</joint_name><topic>{ns}/right_jaw/cmd_pos</topic><p_gain>1200</p_gain><i_gain>100</i_gain><d_gain>25</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>left_upper_jaw_joint</joint_name><topic>{ns}/left_jaw/cmd_pos</topic><p_gain>500</p_gain><i_gain>40</i_gain><d_gain>14</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>right_upper_jaw_joint</joint_name><topic>{ns}/right_jaw/cmd_pos</topic><p_gain>500</p_gain><i_gain>40</i_gain><d_gain>14</d_gain>
    </plugin>
  </model>
</sdf>
"""


def build_br_sdf(team: str) -> str:
    ns = f"/{team}/br"
    model_name = f"{team}_br"
    body_rgb = "0.75 0.22 0.12 1" if team == "red" else "0.12 0.28 0.78 1"
    # Stowed dimensions: 0.60 x 0.52 x 0.65 m <= 0.70 x 0.70 x 0.70 m.
    # Total mass: 20.5 + 3*0.8 + 2.0 + 1.4 + 0.6 + 2*0.4 + 2*1.15 = 30.0 kg (TR+BR = 54.0 kg <= 60 kg).
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="br_robot_{team}">
    <link name="base_link">
      <pose>0.02 0 0.120 0 0 0</pose>
      <inertial><pose>-0.03 0 0 0 0 0</pose>{box_inertia(20.5, 0.56, 0.42, 0.14)}</inertial>
      <collision name="chassis_col">
        <geometry><box><size>0.56 0.42 0.14</size></box></geometry>
      </collision>
      <visual name="chassis_vis">
        <geometry><box><size>0.56 0.42 0.14</size></box></geometry>
        <material><ambient>{body_rgb}</ambient><diffuse>{body_rgb}</diffuse></material>
      </visual>
      <!-- Mid support roller wheels (low friction, +11mm ground clearance on flat floor) and front/rear casters (+4mm rear, +15mm front) -->
      <collision name="mid_left_col">
        <pose>-0.06 0.18 -0.029 1.5707963 0 0</pose>
        <geometry><cylinder><radius>0.08</radius><length>0.02</length></cylinder></geometry>
        <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface>
      </collision>
      <collision name="mid_right_col">
        <pose>-0.06 -0.18 -0.029 1.5707963 0 0</pose>
        <geometry><cylinder><radius>0.08</radius><length>0.02</length></cylinder></geometry>
        <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface>
      </collision>
      <collision name="caster_front_col">
        <pose>0.23 0 -0.050 0 0 0</pose>
        <geometry><sphere><radius>0.035</radius></sphere></geometry>
        <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface>
      </collision>
      <collision name="caster_rear_col">
        <pose>-0.23 0 -0.081 0 0 0</pose>
        <geometry><sphere><radius>0.035</radius></sphere></geometry>
        <surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface>
      </collision>
      <!-- Mustika open cradle mounted on chassis front-top -->
      <collision name="cradle_bottom">
        <pose>0.12 0 0.08 0 0 0</pose>
        <geometry><box><size>0.18 0.18 0.02</size></box></geometry>
        <surface><friction><ode><mu>1.4</mu><mu2>1.4</mu2></ode></friction></surface>
      </collision>
      <visual name="cradle_vis">
        <pose>0.12 0 0.08 0 0 0</pose>
        <geometry><box><size>0.18 0.18 0.02</size></box></geometry>
        <material><ambient>0.9 0.7 0.2 1</ambient><diffuse>0.9 0.7 0.2 1</diffuse></material>
      </visual>
      <!-- Mast column (height up to 0.65m stowed) -->
      <collision name="mast_col">
        <pose>-0.12 0 0.29 0 0 0</pose>
        <geometry><box><size>0.06 0.09 0.46</size></box></geometry>
      </collision>
      <visual name="mast_vis">
        <pose>-0.12 0 0.29 0 0 0</pose>
        <geometry><box><size>0.06 0.09 0.46</size></box></geometry>
        <material><ambient>0.22 0.22 0.25 1</ambient><diffuse>0.22 0.22 0.25 1</diffuse></material>
      </visual>
      <sensor name="imu_sensor" type="imu">
        <always_on>1</always_on>
        <update_rate>50</update_rate>
        <topic>{ns}/imu</topic>
      </sensor>
    </link>

    <link name="lidar_link">
      <pose>0.22 0 0.25 0 0 0</pose>
      <inertial>{cyl_inertia(0.25, 0.04, 0.05)}</inertial>
      <visual name="vis">
        <geometry><cylinder><radius>0.04</radius><length>0.05</length></cylinder></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <sensor name="gpu_lidar" type="gpu_lidar">
        <always_on>1</always_on>
        <update_rate>15</update_rate>
        <visualize>false</visualize>
        <topic>{ns}/scan</topic>
        <gz_frame_id>{model_name}/lidar_link</gz_frame_id>
        <lidar>
          <scan>
            <horizontal>
              <samples>360</samples>
              <resolution>1</resolution>
              <min_angle>-3.14159265</min_angle>
              <max_angle>3.14159265</max_angle>
            </horizontal>
          </scan>
          <range>
            <min>0.12</min>
            <max>12.0</max>
            <resolution>0.01</resolution>
          </range>
        </lidar>
      </sensor>
    </link>
    <joint name="lidar_fixed" type="fixed">
      <parent>base_link</parent><child>lidar_link</child>
    </joint>

    <!-- Driven wheels -->
    <link name="left_wheel">
      <pose>0.12 0.23 0.08 1.5707963 0 0</pose>
      <inertial>{cyl_inertia(1.0, 0.08, 0.04)}</inertial>
      <collision name="col">
        <geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry>
        <surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface>
      </collision>
      <visual name="vis">
        <geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry>
        <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="left_wheel_joint" type="revolute">
      <parent>base_link</parent><child>left_wheel</child>
      <axis><xyz expressed_in="__model__">0 1 0</xyz></axis>
    </joint>

    <link name="right_wheel">
      <pose>0.12 -0.23 0.08 1.5707963 0 0</pose>
      <inertial>{cyl_inertia(1.0, 0.08, 0.04)}</inertial>
      <collision name="col">
        <geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry>
        <surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface>
      </collision>
      <visual name="vis">
        <geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry>
        <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="right_wheel_joint" type="revolute">
      <parent>base_link</parent><child>right_wheel</child>
      <axis><xyz expressed_in="__model__">0 1 0</xyz></axis>
    </joint>

    <!-- L1->L2 300mm climbing jack-legs + driven climb wheel on rear_leg -->
    <link name="front_leg">
      <pose>0.10 0 0.22 0 0 0</pose>
      <inertial>{box_inertia(1.15, 0.08, 0.34, 0.32)}</inertial>
      <collision name="foot_col">
        <pose>0 0 -0.17 0 0 0</pose>
        <geometry><box><size>0.08 0.34 0.04</size></box></geometry>
        <surface><friction><ode><mu>0.03</mu><mu2>0.03</mu2></ode></friction></surface>
      </collision>
      <visual name="foot_vis">
        <pose>0 0 -0.17 0 0 0</pose>
        <geometry><box><size>0.08 0.34 0.04</size></box></geometry>
        <material><ambient>0.3 0.8 0.4 1</ambient><diffuse>0.3 0.8 0.4 1</diffuse></material>
      </visual>
    </link>
    <joint name="front_leg_joint" type="prismatic">
      <parent>base_link</parent><child>front_leg</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-0.40</lower><upper>0.05</upper><effort>1500</effort><velocity>0.4</velocity></limit></axis>
    </joint>

    <link name="rear_leg">
      <pose>-0.21 0 0.22 0 0 0</pose>
      <inertial>{box_inertia(1.00, 0.08, 0.34, 0.32)}</inertial>
      <visual name="foot_vis">
        <pose>0 0 -0.15 0 0 0</pose>
        <geometry><box><size>0.06 0.32 0.04</size></box></geometry>
        <material><ambient>0.3 0.8 0.4 1</ambient><diffuse>0.3 0.8 0.4 1</diffuse></material>
      </visual>
    </link>
    <joint name="rear_leg_joint" type="prismatic">
      <parent>base_link</parent><child>rear_leg</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-0.40</lower><upper>0.05</upper><effort>1500</effort><velocity>0.4</velocity></limit></axis>
    </joint>

    <link name="rear_climb_wheel">
      <pose>-0.21 0 0.07 1.5707963 0 0</pose>
      <inertial>{cyl_inertia(0.45, 0.04, 0.28)}</inertial>
      <collision name="col">
        <geometry><cylinder><radius>0.04</radius><length>0.28</length></cylinder></geometry>
        <surface><friction><ode><mu>1.6</mu><mu2>1.6</mu2></ode></friction></surface>
      </collision>
      <visual name="vis">
        <geometry><cylinder><radius>0.04</radius><length>0.28</length></cylinder></geometry>
        <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="rear_climb_wheel_joint" type="revolute">
      <parent>rear_leg</parent><child>rear_climb_wheel</child>
      <axis><xyz expressed_in="__model__">0 1 0</xyz></axis>
    </joint>

    <!-- Vertical lift carriage (0 .. 0.61m; max upper jaw top 0.57+0.61 = 1.18m <= 1.20m ABU V1.1 Rule 11.7) -->
    <link name="lift_link">
      <pose>-0.02 0 0.13 0 0 0</pose>
      <inertial>{box_inertia(2.0, 0.14, 0.18, 0.08)}</inertial>
      <visual name="vis">
        <geometry><box><size>0.14 0.18 0.08</size></box></geometry>
        <material><ambient>0.4 0.4 0.45 1</ambient><diffuse>0.4 0.4 0.45 1</diffuse></material>
      </visual>
    </link>
    <joint name="lift_joint" type="prismatic">
      <parent>base_link</parent><child>lift_link</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-0.05</lower><upper>0.61</upper><effort>300</effort><velocity>0.6</velocity></limit></axis>
    </joint>

    <link name="camera_link">
      <pose>0.16 0 0.47 0 0.18 0</pose>
      <inertial>{box_inertia(0.25, 0.05, 0.10, 0.05)}</inertial>
      <visual name="vis">
        <geometry><box><size>0.05 0.10 0.05</size></box></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <sensor name="rgbd_camera" type="rgbd_camera">
        <always_on>1</always_on>
        <update_rate>10</update_rate>
        <visualize>false</visualize>
        <topic>{ns}/rgbd</topic>
        <gz_frame_id>{model_name}/camera_link</gz_frame_id>
        <camera>
          <horizontal_fov>1.22</horizontal_fov>
          <image><width>320</width><height>240</height><format>R8G8B8</format></image>
          <clip><near>0.10</near><far>8.0</far></clip>
        </camera>
      </sensor>
    </link>
    <joint name="cam_tilt_joint" type="revolute">
      <parent>base_link</parent><child>camera_link</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-0.7</lower><upper>0.7</upper><effort>20</effort><velocity>2.0</velocity></limit></axis>
    </joint>

    <!-- Horizontal extend arm (0 .. 0.62m) -->
    <link name="extend_link">
      <pose>0.14 0 0.13 0 0 0</pose>
      <inertial>{box_inertia(1.4, 0.22, 0.14, 0.05)}</inertial>
      <visual name="vis">
        <geometry><box><size>0.22 0.14 0.05</size></box></geometry>
        <material><ambient>0.6 0.6 0.65 1</ambient><diffuse>0.6 0.6 0.65 1</diffuse></material>
      </visual>
    </link>
    <joint name="extend_joint" type="prismatic">
      <parent>lift_link</parent><child>extend_link</child>
      <axis><xyz>1 0 0</xyz><limit><lower>0.0</lower><upper>0.62</upper><effort>180</effort><velocity>0.8</velocity></limit></axis>
    </joint>

    <!-- Wrist pitch joint around Y (+-90 deg flips Sky Red/Blue top face; +0.21m finger offset saves 0.15m lift height) -->
    <link name="wrist_link">
      <pose>0.11 0 0.13 0 0 0</pose>
      <inertial>{cyl_inertia(0.6, 0.05, 0.08)}</inertial>
      <visual name="vis">
        <pose>0 0 0 1.5707963 0 0</pose>
        <geometry><cylinder><radius>0.04</radius><length>0.06</length></cylinder></geometry>
        <material><ambient>0.3 0.3 0.35 1</ambient><diffuse>0.3 0.3 0.35 1</diffuse></material>
      </visual>
    </link>
    <joint name="wrist_roll_joint" type="revolute">
      <parent>extend_link</parent><child>wrist_link</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-3.2</lower><upper>3.2</upper><effort>80</effort><velocity>3.0</velocity></limit></axis>
    </joint>

    <link name="left_jaw">
      <pose>0.32 0.192 0.13 0 0 0</pose>
      <inertial>{box_inertia(0.6, 0.20, 0.014, 0.14)}</inertial>
      <collision name="col">
        <geometry><box><size>0.20 0.014 0.14</size></box></geometry>
        <surface>
          <friction><ode><mu>8.0</mu><mu2>8.0</mu2></ode></friction>
          <contact><ode><kp>10000</kp><kd>250</kd><min_depth>0.003</min_depth></ode></contact>
        </surface>
      </collision>
      <visual name="vis">
        <geometry><box><size>0.20 0.014 0.14</size></box></geometry>
        <material><ambient>0.85 0.65 0.15 1</ambient><diffuse>0.85 0.65 0.15 1</diffuse></material>
      </visual>
      <sensor name="left_jaw_contact" type="contact">
        <contact><collision>col</collision></contact>
      </sensor>
    </link>
    <joint name="left_jaw_joint" type="prismatic">
      <parent>wrist_link</parent><child>left_jaw</child>
      <axis><xyz>0 -1 0</xyz><limit><lower>-0.045</lower><upper>0.18</upper><effort>300</effort><velocity>0.5</velocity></limit></axis>
    </joint>

    <link name="right_jaw">
      <pose>0.32 -0.192 0.13 0 0 0</pose>
      <inertial>{box_inertia(0.6, 0.20, 0.014, 0.14)}</inertial>
      <collision name="col">
        <geometry><box><size>0.20 0.014 0.14</size></box></geometry>
        <surface>
          <friction><ode><mu>8.0</mu><mu2>8.0</mu2></ode></friction>
          <contact><ode><kp>10000</kp><kd>250</kd><min_depth>0.003</min_depth></ode></contact>
        </surface>
      </collision>
      <visual name="vis">
        <geometry><box><size>0.20 0.014 0.14</size></box></geometry>
        <material><ambient>0.85 0.65 0.15 1</ambient><diffuse>0.85 0.65 0.15 1</diffuse></material>
      </visual>
      <sensor name="right_jaw_contact" type="contact">
        <contact><collision>col</collision></contact>
      </sensor>
    </link>
    <joint name="right_jaw_joint" type="prismatic">
      <parent>wrist_link</parent><child>right_jaw</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-0.045</lower><upper>0.18</upper><effort>300</effort><velocity>0.5</velocity></limit></axis>
    </joint>

    <!-- Independent upper jaw fingers on extend_link (bottom z=0.49m clears pitched lower jaw/Sky; top <= 0.57 + 0.61 = 1.18m) -->
    <link name="left_upper_jaw">
      <pose>0.32 0.192 0.53 0 0 0</pose>
      <inertial>{box_inertia(0.25, 0.20, 0.014, 0.08)}</inertial>
      <collision name="col">
        <geometry><box><size>0.20 0.014 0.08</size></box></geometry>
        <surface>
          <friction><ode><mu>8.0</mu><mu2>8.0</mu2></ode></friction>
          <contact><ode><kp>10000</kp><kd>250</kd><min_depth>0.003</min_depth></ode></contact>
        </surface>
      </collision>
      <visual name="vis">
        <geometry><box><size>0.20 0.014 0.08</size></box></geometry>
        <material><ambient>0.85 0.65 0.15 1</ambient><diffuse>0.85 0.65 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="left_upper_jaw_joint" type="prismatic">
      <parent>extend_link</parent><child>left_upper_jaw</child>
      <axis><xyz>0 -1 0</xyz><limit><lower>-0.045</lower><upper>0.18</upper><effort>300</effort><velocity>0.5</velocity></limit></axis>
    </joint>

    <link name="right_upper_jaw">
      <pose>0.32 -0.192 0.53 0 0 0</pose>
      <inertial>{box_inertia(0.25, 0.20, 0.014, 0.08)}</inertial>
      <collision name="col">
        <geometry><box><size>0.20 0.014 0.08</size></box></geometry>
        <surface>
          <friction><ode><mu>8.0</mu><mu2>8.0</mu2></ode></friction>
          <contact><ode><kp>10000</kp><kd>250</kd><min_depth>0.003</min_depth></ode></contact>
        </surface>
      </collision>
      <visual name="vis">
        <geometry><box><size>0.20 0.014 0.08</size></box></geometry>
        <material><ambient>0.85 0.65 0.15 1</ambient><diffuse>0.85 0.65 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="right_upper_jaw_joint" type="prismatic">
      <parent>extend_link</parent><child>right_upper_jaw</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-0.045</lower><upper>0.18</upper><effort>300</effort><velocity>0.5</velocity></limit></axis>
    </joint>

    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>left_wheel_joint</left_joint>
      <right_joint>right_wheel_joint</right_joint>
      <wheel_separation>0.46</wheel_separation>
      <wheel_radius>0.08</wheel_radius>
      <max_linear_acceleration>2.0</max_linear_acceleration>
      <max_angular_acceleration>4.0</max_angular_acceleration>
      <topic>{ns}/cmd_vel</topic>
      <odom_topic>{ns}/odom</odom_topic>
      <tf_topic>{ns}/tf</tf_topic>
      <frame_id>{model_name}/odom</frame_id>
      <child_frame_id>{model_name}/base_link</child_frame_id>
      <odom_publish_frequency>50</odom_publish_frequency>
    </plugin>

    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>{ns}/joint_states</topic>
    </plugin>

    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>lift_joint</joint_name><topic>{ns}/lift/cmd_pos</topic><p_gain>900</p_gain><i_gain>120</i_gain><d_gain>95</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>extend_joint</joint_name><topic>{ns}/extend/cmd_pos</topic><p_gain>220</p_gain><i_gain>10</i_gain><d_gain>32</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>wrist_roll_joint</joint_name><topic>{ns}/wrist_roll/cmd_pos</topic><p_gain>55</p_gain><i_gain>5</i_gain><d_gain>1.0</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>cam_tilt_joint</joint_name><topic>{ns}/cam_tilt/cmd_pos</topic><p_gain>0.40</p_gain><i_gain>0.02</i_gain><d_gain>0.015</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>left_jaw_joint</joint_name><topic>{ns}/left_jaw/cmd_pos</topic><p_gain>1200</p_gain><i_gain>100</i_gain><d_gain>25</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>right_jaw_joint</joint_name><topic>{ns}/right_jaw/cmd_pos</topic><p_gain>1200</p_gain><i_gain>100</i_gain><d_gain>25</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>left_upper_jaw_joint</joint_name><topic>{ns}/left_jaw/cmd_pos</topic><p_gain>500</p_gain><i_gain>40</i_gain><d_gain>14</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>right_upper_jaw_joint</joint_name><topic>{ns}/right_jaw/cmd_pos</topic><p_gain>500</p_gain><i_gain>40</i_gain><d_gain>14</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>front_leg_joint</joint_name><topic>{ns}/front_leg/cmd_pos</topic><p_gain>1800</p_gain><i_gain>80</i_gain><d_gain>160</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>rear_leg_joint</joint_name><topic>{ns}/rear_leg/cmd_pos</topic><p_gain>1800</p_gain><i_gain>80</i_gain><d_gain>160</d_gain>
    </plugin>
    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>rear_climb_wheel_joint</joint_name><topic>{ns}/climb_wheel/cmd_vel</topic>
    </plugin>
  </model>
</sdf>
"""


def main() -> int:
    for team in ("red", "blue"):
        for kind, fn in (("tr", build_tr_sdf), ("br", build_br_sdf)):
            mdir = ROOT / "sim" / "models" / f"{kind}_robot_{team}"
            mdir.mkdir(parents=True, exist_ok=True)
            (mdir / "model.config").write_text(f"""<?xml version="1.0"?>
<model>
  <name>{kind}_robot_{team}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
</model>
""", encoding="utf-8")
            (mdir / "model.sdf").write_text(fn(team), encoding="utf-8")
    print("Generated tr_robot_{red,blue} and br_robot_{red,blue} SDF models.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
