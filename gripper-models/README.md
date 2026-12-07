# CRANE+ V2 グリッパーモデル集

| モデル | 機構 | ファイル |
| --- | --- | --- |
| [2サーボ手首グリッパー](wrist-roll-gripper-ax12/) | 手首をロールさせる AX-12A と、可動爪を開閉する AX-12A を各1台使用 | [純正4穴用アダプターSTL](wrist-roll-gripper-ax12/stl/arm_adapter.stl) · [組立STEP](wrist-roll-gripper-ax12/assembly.step) · [印刷用STL 6点](wrist-roll-gripper-ax12/stl/) · [組立手順](wrist-roll-gripper-ax12/README.md) |
| [SO-101風 固定爪グリッパー](so101-gripper-ax12/) | AX-12A 1台で片側の爪を開閉。差し込み式TPUパッドとD415治具付き | [取付プレビュー](so101-gripper-ax12/preview_on_arm.png) · [設計スクリプト](so101-gripper-ax12/gripper.py) |
| [平行グリッパー](solarian-gripper1-ax12/) | AX-12A 1台でリンクを駆動し、レール上の2本の指を左右対称に開閉 | [組立STEP](solarian-gripper1-ax12/assembly.step) · [部品表・組立手順](solarian-gripper1-ax12/README.md) |

2サーボ版の全閉位置では、左右のTPUパッドを合わせて 1.00 mm 圧縮する設計です。[接触位置と重なりを示す断面図](wrist-roll-gripper-ax12/tpu-pad-closure.png)
