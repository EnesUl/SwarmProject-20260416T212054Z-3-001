#!/bin/bash
# Gazebo zaten açıkken bu scripti çalıştır
# QR marker'ları ve iniş padlerini sahneye ekler

echo "QR marker'lar spawn ediliyor..."

# QR 1 — 30m kuzey
gz model --spawn-file=$HOME/px4/Tools/simulation/gz/models/qr_marker_1/model.sdf \
         --model-name=qr_marker_1 \
         -x 30 -y 0 -z 0.01 2>/dev/null \
|| gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$HOME/px4/Tools/simulation/gz/models/qr_marker_1/model.sdf\", name: \"qr_marker_1\", pose: {position: {x:30, y:0, z:0.01}}"

sleep 0.5

# QR 4 — 30m kuzey, 30m doğu
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$HOME/px4/Tools/simulation/gz/models/qr_marker_4/model.sdf\", name: \"qr_marker_4\", pose: {position: {x:30, y:30, z:0.01}}"
sleep 0.5

# QR 2 — 30m doğu
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$HOME/px4/Tools/simulation/gz/models/qr_marker_2/model.sdf\", name: \"qr_marker_2\", pose: {position: {x:0, y:30, z:0.01}}"
sleep 0.5

# QR 3 — 10m güney, 20m doğu
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$HOME/px4/Tools/simulation/gz/models/qr_marker_3/model.sdf\", name: \"qr_marker_3\", pose: {position: {x:-10, y:20, z:0.01}}"
sleep 0.5

# QR 5 — 20m güney
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$HOME/px4/Tools/simulation/gz/models/qr_marker_5/model.sdf\", name: \"qr_marker_5\", pose: {position: {x:-20, y:0, z:0.01}}"
sleep 0.5

# QR 6 — 10m kuzey, 15m batı
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf_filename: \"$HOME/px4/Tools/simulation/gz/models/qr_marker_6/model.sdf\", name: \"qr_marker_6\", pose: {position: {x:10, y:-15, z:0.01}}"
sleep 0.5

# Kırmızı iniş padi
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf: \"<sdf version='1.9'><model name='landing_pad_red'><static>true</static><link name='link'><visual name='v'><geometry><cylinder><radius>0.75</radius><length>0.05</length></cylinder></geometry><material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse></material></visual><collision name='c'><geometry><cylinder><radius>0.75</radius><length>0.05</length></cylinder></geometry></collision></link></model></sdf>\", name: \"landing_pad_red\", pose: {position: {x:15, y:10, z:0.025}}"
sleep 0.5

# Mavi iniş padi
gz service -s /world/default/create \
   --reqtype gz.msgs.EntityFactory \
   --reptype gz.msgs.Boolean \
   --timeout 2000 \
   --req "sdf: \"<sdf version='1.9'><model name='landing_pad_blue'><static>true</static><link name='link'><visual name='v'><geometry><cylinder><radius>0.75</radius><length>0.05</length></cylinder></geometry><material><ambient>0.1 0.1 0.9 1</ambient><diffuse>0.1 0.1 0.9 1</diffuse></material></visual><collision name='c'><geometry><cylinder><radius>0.75</radius><length>0.05</length></cylinder></geometry></collision></link></model></sdf>\", name: \"landing_pad_blue\", pose: {position: {x:20, y:-5, z:0.025}}"

echo ""
echo "Spawn tamamlandı. Kontrol:"
gz model --list 2>/dev/null