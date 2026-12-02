---
id: animation
title: Animation graphs and motion matching
description: Blend clips, synchronize locomotion and transition between motion samples.
section: CyKine
order: 30
parent: overview
revision: 1
---
## Graphs and states {#graph}

Build an `AnimGraph` from clip, 1D/2D BlendSpace, two-way blend, layered, additive and state-machine nodes, then compile it before creating instances. A compiled graph uses a flat node table. Allocate each instance's pose stack before evaluation.

State-machine parameters are float, bool or trigger values. Conditions combine with AND; transitions support normalized exit times, priorities, any-state transitions and interruption. Choose Crossfade, Inertialize or Immediate according to the desired continuity.

## Synchronization and events {#sync}

Use SyncGroups for locomotion clips that must agree on phase. The highest-weight member leads the shared phase accumulator. Marker mode aligns authored segments such as left/right foot contacts; normalized mode aligns the whole cycle. Notifies include instant events and Begin/End windows. Equal-time events and markers retain source order. Filter low-weight footstep events in the audio consumer when appropriate.

## Inertialization {#inertial}

`Inertializer` captures the offset and velocity between outgoing and incoming poses, then decays them with a quintic or cubic curve. It avoids evaluating two complete graphs throughout a transition. `start()` uses previous poses; `startFromPose()` starts with zero offset velocity and is used for GPU promotion and get-up transitions. Preserve pose history and use a consistent timestep.

## Motion matching {#matching}

`MotionDbBuilder` samples clips into 27-dimensional root-space features: foot positions/velocities, hip velocity and predicted trajectory positions/directions. `MotionMatchingController` searches weighted normalized features at `searchInterval`, applies continuation bias and excludes nearby frames of the current clip. `trajectoryHalflife` controls trajectory smoothing. Each selected jump starts inertialization.

Prepare the database during cooking and feed trajectory goals from navigation. See `examples/MotionMatchingAndIkDemo.cpp` in the source distribution for the combined workflow.
