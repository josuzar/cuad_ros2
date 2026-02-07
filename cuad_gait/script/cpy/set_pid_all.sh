#!/bin/bash

# --------- Valores PID ---------
P=40.0
I=0.0
D=2.0
# -------------------------------

CTRL=/joint_group_effort_controller

JOINTS=(
  torso_cadera_back_iz cadera_antebrazo_back_iz antebrazo_brazo_back_iz
  torso_cadera_back_de cadera_antebrazo_back_de antebrazo_brazo_back_de
  torso_cadera_ade_iz  cadera_antebrazo_ade_iz  antebrazo_brazo_ade_iz
  torso_cadera_ade_de  cadera_antebrazo_ade_de  antebrazo_brazo_ade_de
)

# 1️⃣ Detener controlador
#ros2 control switch_controllers --deactivate joint_group_effort_controller

# 2️⃣ Cambiar PID
for j in "${JOINTS[@]}"
do
  ros2 param set $CTRL gains.$j.p $P
  ros2 param set $CTRL gains.$j.i $I
  ros2 param set $CTRL gains.$j.d $D
done

# 3️⃣ Reactivar controlador
#ros2 control switch_controllers --activate joint_group_effort_controller

echo "✅ PID aplicado: P=$P I=$I D=$D"
