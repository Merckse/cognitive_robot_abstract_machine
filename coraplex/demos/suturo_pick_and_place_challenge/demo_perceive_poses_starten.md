# `demo_perceive_poses.py` starten (Branch `pick_n_place`, echte HSR)

Toya parkt den Arm, fährt den Torso hoch, schaut auf den Esstisch und loggt die Pose
jedes Objekts, das RoboKudo (YOLO + FoundationPose) sieht. Toya fährt nicht und greift
nichts.

## Voraussetzungen

- `nvidia-smi` zeigt die GPU (sonst im GRUB Kernel 7.0.0-43 wählen).
- Laptop im Roboter-Netz, `ROS_DOMAIN_ID=5` (Standard aus `~/.bashrc`).
- Toya steht vor dem Esstisch.
- Einmalig: venv `pick_and_place` mit TensorRT (siehe `demo_pick_and_place_m1_starten.txt`, Schritt 0).

## In jedem Terminal zuerst

```bash
workon pick_and_place
export PYTHONPATH=$(echo "$PYTHONPATH" | tr ':' '\n' | grep -v -E "robokudo_ws/build/robokudo/src|robokudo_ws/install/robokudo/lib" | paste -sd:)
export CRAM_ORM_BUILD=never
DEMO=~/libs/cram-suturo/cognitive_robot_abstract_machine/coraplex/demos/suturo_pick_and_place_challenge
```

## Terminal 1: Roboter vorbereiten

```bash
hsr_start
```

- Im Fenster `ssh_admin` muss `gestoppt` stehen. Sonst laufen die TMC-Lokalisierer neben
  AMCL weiter: `~/HSR_START/ssh_admin_stop_localizers.sh`
- In RViz **2D Pose Estimate** setzen, bis Toya auf der Karte richtig steht.

## Terminal 2: Giskard (`hsr_velocity`)

```bash
export PYTHONPATH=$DEMO:$PYTHONPATH
python ~/libs/cram-suturo/cognitive_robot_abstract_machine/giskardpy/src/giskardpy/middleware/ros2/scripts/iai_robots/hsr/hsr_velocity.py
```

Warten bis `giskard is ready`. Der Demo-Ordner muss auf dem `PYTHONPATH` stehen, sonst
kann Giskard die Klassen der Demo nicht importieren (`RequiredWorldUpdateNotAppliedError`).

## Terminal 3: RoboKudo

```bash
cd $DEMO/perception/robot
python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception_m1_robokudo
```

- Muss aus `perception/robot` gestartet werden. Nicht `ros2 run robokudo main` benutzen
  (altes robokudo).
- Stürzt der Open3D-Viewer ab: `_no3d` anhängen.

## Terminal 4: die Demo

```bash
cd $DEMO
python demo_perceive_poses.py
```

Die Ausgabe sieht pro Objekt so aus:

```
<klasse>: world xyz=[x, y, z] rpy_deg=[r, p, y], base xyz=[...] rpy_deg=[...]
```

## Wenn etwas nicht geht

| Meldung | Lösung |
|---|---|
| `No module named robokudo.scripts` / `...detected_objects_announcer` | PYTHONPATH-Filter vergessen |
| `No module named argcomplete` / `needs TensorRT 10` | TensorRT-Pakete neu installieren (Schritt 0.3 der m1-Anleitung) |
| CUDA-Fehler 100 | keine GPU: Kernel 7.0.0-43 booten |
| `RequiredWorldUpdateNotAppliedError` | Giskard ohne `$DEMO` auf dem `PYTHONPATH` gestartet |
| Demo wartet still bis zu 300 s | Giskard läuft nicht |
| Toya springt auf der Karte | TMC-Lokalisierer laufen noch, Pose neu setzen |
