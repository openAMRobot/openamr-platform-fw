/* SPDX-License-Identifier: MIT */
/*
 * Option A (ZLTECH ZLAC8015D, CANopen) drive geometry, per profile.
 *
 * Track: 0.46 m, the lab track measured by the owner, given for Option A in
 * the 2026-12-03 requirements. The 2.0 robot description
 * (openamr-platform-sw ros2/src/openamrobot_description/urdf/robo_urdf.urdf.xacro,
 * gazebo_control.xacro and openamrobot_sil/config/sil.yaml) gives 0.400 m
 * only as a placeholder with decision DRIVE-TRACK open, so that is not a
 * different Option A value and 0.46 m applies.
 *
 * Wheel loaded radius: 0.098 m (owner).
 *
 * Other profiles define their own values; drive_core takes geometry as
 * configuration and has no default.
 */
#ifndef OAMR_ZLAC_PROFILE_GEOMETRY_H
#define OAMR_ZLAC_PROFILE_GEOMETRY_H

#define OAMR_ZLAC_TRACK_M 0.46f
#define OAMR_ZLAC_WHEEL_LOADED_RADIUS_M 0.098f

#endif /* OAMR_ZLAC_PROFILE_GEOMETRY_H */
