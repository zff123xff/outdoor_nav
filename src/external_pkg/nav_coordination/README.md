# Real navigation coordination components

`coordination.launch.py` starts the three namespaced nodes by default and does not start a robot
or issue motion. Intended for the future `lidar_mapping` and `network_nav`
launch compositions. The public real launch still blocks those modes until their
localization, controller and primitive contracts are connected.

- `localization_readiness`: watches valid stamped `odom`, `livox/lidar`
  PointCloud2, fresh `map -> base_link` TF and `localization_state` (healthy
  state `1` by default). Publishes a latched `navigation/localization_ready`
  Bool and diagnostic JSON on `navigation/localization_status`.
- `task_coordinator_v2`: exposes `navigation/acquire_task`, `renew_task`, and
  `release_task` services from `task_interfaces`. The task kind must match
  allowed task kind for `nav_mode`, readiness must be fresh, request ID must be unique, and the owner
  must renew before the 2-second lease expires. Publishes
  `navigation/task_active` and `navigation/task_ownership`.
- `navigation_velocity_gate`: takes `cmd_vel_nav_raw` Twist and publishes
  `cmd_vel_nav` only while readiness and task lease messages are fresh and the
  latest command is finite and recent. Otherwise publishes zero at 20 Hz.
  This gates navigation; `cmd_vel_remote` remains independent through twist_mux.

A future LIO composition must remap controller `cmd_vel` to `cmd_vel_nav_raw`,
then connect `cmd_vel_nav` to the existing twist_mux. Start only one copy of
these nodes per robot. All relative topics/services resolve under the supplied
robot namespace. The current point mode now routes controller output through `cmd_vel_nav_raw` and the gate. It disables the V2 task coordinator and the lease requirement because its existing task protocol has no lease calls; it still requires fresh odom, cloud and TF. New modes require the lease.

Acquisition is an admission/lease mechanism, not an Action executor. A future
primitive executor must acquire, renew throughout execution, cancel its
FollowPath goal on lease loss, and release after motion stops. The gate provides
a second fail-closed layer; it does not own the controller Action.

The LIO status integer and health policy must be confirmed against the actual
LIO build before enabling real motion. Set `healthy_localization_states` to the
confirmed values; an unknown value remains not ready. The state timestamp must
also stay fresh. A TF/odom/pointcloud message with stale or invalid timestamp
is ignored.
