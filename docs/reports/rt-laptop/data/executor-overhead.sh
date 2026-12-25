#!/bin/bash
# n executor seconds
S=${PROBE_WORK:?a work directory}; n=$1; ex=$2; D=$S/$ex-$n; rm -rf $D; mkdir -p $D/probe; cd $D
source /opt/ros/jazzy/setup.bash; source ~/repos/play_launch/install/setup.bash
{ echo '<launch><node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">'
for i in $(seq 0 $((n-1))); do echo "<composable_node pkg=\"play_launch_container\" plugin=\"play_launch_container::RankProbe\" name=\"s$i\"><param name=\"source\" value=\"true\"/></composable_node>"; done
echo '</node_container></launch>'; } > p.launch.xml
cat > p.contract.yaml <<'Y'
nodes:
  s0:
    pub: { urgent: {} }
    paths:
      urgent: { trigger: { timer: { rate: 47Hz } }, output: [urgent], max_latency: 20ms }
topics:
  /probe/urgent: { type: rcl_interfaces/msg/Log, pub: [s0/urgent], external: { side: sub } }
Y
echo 'target: posix
priority_assignment: manual
overrides:
  box: { sched_class: SCHED_FIFO, priority: 20, core: 4, budget: 1ms }
  s0: { budget: 1ms }' > p.system.posix.yaml
echo "realtime: { executor: $ex }
interception: { enabled: true, events: true }" > c.yaml
export PROBE_DIR=$D/probe PLAY_LAUNCH_INTERCEPTION_SO=${PROBE_SO_DIR:?}/libplay_launch_interception.so ROS_DOMAIN_ID=77
~/repos/play_launch/install/play_launch/lib/play_launch/play_launch launch --disable-web-ui --disable-monitoring --disable-diagnostics --enforce-rules off --sched-apply strict --config c.yaml p.launch.xml > run.log 2>&1 & L=$!
sleep $3; kill -INT $L; wait $L; grep -h "run by rank" -r play_log/latest/node/*/{out,err} | tail -1; ls probe | wc -l
