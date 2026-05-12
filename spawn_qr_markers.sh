#!/bin/bash
# spawn_qr_markers.sh


QR_BASE="$HOME/px4/Tools/simulation/gz/models"

echo "QR marker'lar ve iniş padleri spawn ediliyor..."

# ── QR 1: NED(0, 30) → Gazebo(x=30, y=0) ─────────────────────────────────────
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$QR_BASE/qr_marker_1/model.sdf\", name: \"qr_marker_1\", pose: {position: {x:30, y:0, z:0.01}}"
sleep 0.5

# ── QR 4: NED(30, 30) → Gazebo(x=30, y=30) ───────────────────────────────────
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$QR_BASE/qr_marker_4/model.sdf\", name: \"qr_marker_4\", pose: {position: {x:30, y:30, z:0.01}}"
sleep 0.5

# ── QR 2: NED(30, 0) → Gazebo(x=0, y=30) ─────────────────────────────────────
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$QR_BASE/qr_marker_2/model.sdf\", name: \"qr_marker_2\", pose: {position: {x:0, y:30, z:0.01}}"
sleep 0.5

# ── QR 3: NED(-5, -10) → Gazebo(x=-10, y=-5) ─────────────────────────────────
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$QR_BASE/qr_marker_3/model.sdf\", name: \"qr_marker_3\", pose: {position: {x:-10, y:-5, z:0.01}}"
sleep 0.5

# ── QR 5: NED(-20, 0) → Gazebo(x=0, y=-20) ───────────────────────────────────
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$QR_BASE/qr_marker_5/model.sdf\", name: \"qr_marker_5\", pose: {position: {x:0, y:-20, z:0.01}}"
sleep 0.5

# ── QR 6: NED(10, -15) → Gazebo(x=-15, y=10) ─────────────────────────────────
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$QR_BASE/qr_marker_6/model.sdf\", name: \"qr_marker_6\", pose: {position: {x:-15, y:10, z:0.01}}"
sleep 0.5

# ── Kırmızı iniş padi: NED(15, 10) → Gazebo(x=10, y=15) ──────────────────────
# Kırmızı iniş padi: NED(N=20, E=-20) → Gazebo(x=-20, y=20)
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf: \"<sdf version='1.9'><model name='landing_pad_red'><static>true</static><link name='link'><visual name='v'><geometry><cylinder><radius>3.5</radius><length>0.05</length></cylinder></geometry><material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse><emissive>0.8 0 0 1</emissive><pbr><metal><albedo_map></albedo_map><emissive_map></emissive_map><metalness>0</metalness></metal></pbr></material></visual><collision name='c'><geometry><cylinder><radius>1.5</radius><length>0.05</length></cylinder></geometry></collision></link></model></sdf>\", name: \"landing_pad_red\", pose: {position: {x:-5, y:8, z:0.025}}"
sleep 0.5

# ── Mavi iniş padi: NED(20, -5) → Gazebo(x=-5, y=20) ─────────────────────────
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf: \"<sdf version='1.9'><model name='landing_pad_blue'><static>true</static><link name='link'><visual name='v'><geometry><cylinder><radius>1.5</radius><length>0.05</length></cylinder></geometry><material><ambient>0 0 1 1</ambient><diffuse>0 0 1 1</diffuse><emissive>0 0 0.8 1</emissive><pbr><metal><albedo_map></albedo_map><emissive_map></emissive_map><metalness>0</metalness></metal></pbr></material></visual><collision name='c'><geometry><cylinder><radius>1.5</radius><length>0.05</length></cylinder></geometry></collision></link></model></sdf>\", name: \"landing_pad_blue\", pose: {position: {x:-20, y:20, z:0.025}}"

echo ""
echo "Spawn tamamlandi. Model listesi:"
gz model --list 2>/dev/null
