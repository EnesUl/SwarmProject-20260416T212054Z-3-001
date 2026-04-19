#!/bin/bash
cd ~/px4 || exit 1

pkill -9 -f "TeknofestSwarm" 2>/dev/null
pkill -9 -f "bin/px4" 2>/dev/null
pkill -9 -f "gz sim" 2>/dev/null
sleep 3

echo "=== Drone 0 ==="
PX4_SYS_AUTOSTART=4010 \
PX4_SIM_MODEL=gz_x500_mono_cam \
PX4_GZ_MODEL_POSE="0,0,0.3,0,0,0" \
./build/px4_sitl_default/bin/px4 -i 0 -d > /tmp/px4_0.log 2>&1 &

echo "Gazebo ve bridge bekleniyor..."
for i in $(seq 1 60); do
    gz topic -l 2>/dev/null | grep -q "x500_mono_cam" && echo "Drone 0 hazir (${i}s)" && break
    sleep 1
done
sleep 4

echo "=== Drone 1 ==="
PX4_GZ_STANDALONE=1 \
PX4_SYS_AUTOSTART=4010 \
PX4_SIM_MODEL=gz_x500_mono_cam \
PX4_GZ_MODEL_POSE="0,5,0.3,0,0,0" \
./build/px4_sitl_default/bin/px4 -i 1 -d > /tmp/px4_1.log 2>&1 &
sleep 8

echo "=== Drone 2 ==="
PX4_GZ_STANDALONE=1 \
PX4_SYS_AUTOSTART=4010 \
PX4_SIM_MODEL=gz_x500_mono_cam \
PX4_GZ_MODEL_POSE="0,-5,0.3,0,0,0" \
./build/px4_sitl_default/bin/px4 -i 2 -d > /tmp/px4_2.log 2>&1 &
sleep 8

echo ""
echo "Spawn kontrol:"
gz model --list 2>/dev/null

echo ""
echo "PX4 processleri:"
ps aux | grep "bin/px4" | grep -v grep

echo ""
echo "Log kontrol:"
echo "tail -20 /tmp/px4_0.log"
echo "tail -20 /tmp/px4_1.log"
echo "tail -20 /tmp/px4_2.log"
wait