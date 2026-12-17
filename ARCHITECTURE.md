# haru2027 のアーキテクチャ

[環境構築と実行](README.md) · [実機の入出力](ros2/haru27_hardware/README.md)

**試合全体を C++ の `Match` が進め、フロント（かご）1本の搬送手順を行動ツリー `DeliverFront` が担当する。** 走行中は機体の推定姿勢を MPC に戻し、球やかごを扱うときはカメラと爪の観測で次の動作を決める。採点用の審判は制御から独立している。

![試合の制御ループ。走行と機構の指令がMuJoCoに入り、自己位置と作業状態の推定が機体側に戻る。審判には物理状態だけが渡る。](assets/architecture.svg)

## 起動モードとプロセス構成

| Docker Compose のサービス | 起動するもの | 何を検証するか |
| --- | --- | --- |
| `match` | [run_match](ros2/haru27_sim/src/run_match.cpp) が制御、MuJoCo、任意の審判を1プロセスで実行 | 初期配置からクリアまでの動作と成立時刻。物理時計を2 msずつ進める |
| `webgui` | [live_match](ros2/haru27_sim/src/live_match.cpp) と [web_node](ros2/haru27_webgui/web_node.py) を[同時に起動](ros2/haru27_webgui/launch/webgui.launch.xml) | 同じ `Match` を実時間に合わせて動かし、手動介入、自動復帰、通信途絶時の停止を確認。審判は起動しない |
| `sim` | [motion_node](ros2/haru27_navigation/src/motion_node.cpp) と [sim_node](ros2/haru27_sim/src/sim_node.cpp) を[別プロセスで起動](ros2/haru27_sim/launch/drive.launch.xml) | 走行用台車で ROS 2 の目標入力から停止までを検証。球の回収や搬送は行わない |

`match` と `webgui` の走行制御は、共通の C++ ライブラリを直接呼び出す。`sim` では `motion_node` が `/red/goal_pose` または `/red/goal_path` を受けて `/red/cmd_vel` を送り、`sim_node` が推定結果を `/red/odom` で返す。座標系は地図が `map`、車体が `base_link`。

## 試合が進む仕組み

1. **球を回収する。** [前方 RGB-D](ros2/haru27_sim/src/object_perception.hpp) で手前の9球を検出し、回収位置を補正する。最初の4球をキャンプに運ぶ。手元カメラで収納を確認するたびに、かごを1回持ち上げられる。
2. **搬送先を選ぶ。** 次の球を持って [レーンを選択](ros2/haru27_sim/src/opponent_strategy.hpp) し、接近中にかごの上縁を測って停止目標を補正する。既定の順序は第4→第3→第2→第1。対戦試験では相手の観測履歴を入力して待機・退避・再選択を試す。
3. **かごを運ぶ。** [DeliverFront の XML](ros2/haru27_bt/trees/deliver_front.xml) が把持、離床、搬送、投下、接地、解放、退避の順序を決める。各動作と条件の実装は [Match](ros2/haru27_sim/src/match.hpp) にある。離床時に搭載権を1回消費し、収納の確認後にかごを下ろす。
4. **退出を確認する。** 4本の設置後、推定姿勢と直動軸の伸びから機体前端を求め、全ヘッドから出た時刻を記録する。独立審判は物体の投影や接触から、同時に全条件を満たしたかを別途検査する。

### 走行制御とセンサーの更新周期

[軌道生成器](ros2/haru27_navigation/include/haru27_navigation/trajectory.hpp) は区間の開始時に、通行可能な範囲と加減速の制限を満たす候補から所要時間の短い軌道を選ぶ。手動操作からの復帰や退避で経路が変わった場合は再計画する。

| 周期・タイミング | 処理 | 出力 |
| --- | --- | --- |
| 走行中に10 msごと | [Motion](ros2/haru27_navigation/include/haru27_navigation/motion.hpp) が推定姿勢・速度と参照軌道から、20 ms刻みで25ステップ先まで予測 | 最初の加速度から次の車体速度指令を計算 |
| 物理計算の2 msごと | [Arena](ros2/haru27_sim/src/arena.hpp) が地図座標の速度を車体座標に変換し、[独ステ](ros2/haru27_navigation/include/haru27_navigation/swerve.hpp) と[駆動電源の制限](ros2/haru27_navigation/include/haru27_navigation/drive.hpp)を適用 | 操舵4軸、駆動4軸、機構の直動4軸と空圧弁4系統を反映して MuJoCo を1ステップ更新 |
| 物理更新後 | [センサー融合](ros2/haru27_sim/src/mujoco_fusion.hpp) が仮想 IMU 800 Hz、車輪 500 Hz、2D LiDAR 40 Hz を時刻に合わせて処理 | [iEKF](ros2/haru27_navigation/src/planar_iekf.cpp) が姿勢と速度を更新。走査完了時に移動を補正し、遮蔽を考慮して点と地図の線分の距離を縮める |
| 爪は2 msごと、手元画像は投下時に20 msごと | [爪の荷重・開度・昇降量](ros2/haru27_perception/include/haru27_perception/grip_detector.hpp) と[赤球が縁を通過する画像](ros2/haru27_perception/include/haru27_perception/drop_observer.hpp)を評価 | 把持・離床・接地・解放と収納の成否。保持を失った場合や収納を確認できない場合は中止 |

物理時間での周期を示す。バッチ試験では計算にかかった実時間は競技時計に加算されない。

## 操作PCとロボットの通信

ブラウザと `web_node` の間は操作PC内の WebSocket を使う。`web_node` とロボットの間は**各方向4バイト、最大20 Hz**。シミュレーションでは [UNIXドメインのデータグラム](ros2/haru27_webgui/radio.py) で、実機向けの操作局ではシリアル無線で同じ形式を扱う。

| 方向 | パケットの中身 |
| --- | --- |
| 操作PC → ロボット | 手動・自動・停止などのモード、手動走行の許可、連番、前後・左右・旋回の入力 |
| ロボット → 操作PC | 4枠中3枠で推定姿勢、1枠で工程・対象レーン・達成数・時刻を送る。最大15 Hzと5 Hz |

手動介入時には [Match::intervene](ros2/haru27_sim/src/match.hpp) が行動ツリーと機構の指令更新を中断し、手動で走った経路を記録する。自動に戻すと経路を逆にたどり、中断位置から走行を再計画する。手動走行中も物理時計は進むが、一時停止中は止まる。

地図とBTの表示名は操作PCに置き、受信した姿勢から軌跡を描く。画像、点群、ROS 2トピックは無線に流さない。[操作権と送信制御](ros2/haru27_webgui/web_node.py) · [ブラウザ側の復号](ros2/haru27_webgui/static/protocol.js)

## 実機との接続状況

走行と認識の計算は再利用できる。競技手順を実行する `Match` は MuJoCo の `Arena` を直接使うため、現時点で実機に切り替えて試合を通すことはできない。

| 実機側の入口 | 実装済みの範囲 |
| --- | --- |
| [hardware_node](ros2/haru27_hardware/src/hardware_node.cpp) | `red/joint_states` から `red/odom` を生成。既定は車輪のみ。`odometry_source:=iekf` で `red/imu` と `red/scan` を融合 |
| [rgbd_node](ros2/haru27_perception/src/rgbd_node.cpp) | 前方カメラのカラー・整列深度と撮影時の推定姿勢から球とかごの中心を求め、`red/targets` に出力 |
| [robot_io_node](ros2/haru27_hardware/src/robot_io_node.cpp) | 機内の走行・直動・弁指令と無線入力を受け、出力許可を確認して SocketCAN で専用MCUと通信。初期状態は出力禁止 |

残る作業は機体側の競技手順と各ノードの接続、手元 RGB-D と爪の荷重入力、MCUの実装、実機での校正と負荷試験。[機体側I/Oの仕様](ros2/haru27_hardware/README.md) · [前方カメラの入力](ros2/haru27_perception/README.md)

## 変更箇所と検証先

| 変更したいもの | 主な実装 | 確認先 |
| --- | --- | --- |
| フィールド・機構 | [フィールドのサブモジュール](.gitmodules) と [build_match.py](ros2/haru27_sim/models/build_match.py) から `match.xml` を生成 | [機構の寸法](mechanical/README.md)、[カメラ配置](tools/check_camera_mount.py)、[LiDAR配置](tools/check_lidar_mount.py) |
| 走行・推定 | [haru27_navigation](ros2/haru27_navigation) | [走行目標の試験](ros2/haru27_sim/test/test_goal.py)、[推定誤差の集計](tools/evaluate_odometry.py) |
| 競技手順・認識 | [haru27_bt](ros2/haru27_bt)、[haru27_perception](ros2/haru27_perception)、[haru27_sim](ros2/haru27_sim) | [審判の有無と指令の一致](ros2/haru27_sim/test/test_onboard.py)、[相手の観測履歴を使う試験](ros2/haru27_sim/test/test_competition.py) |
| 実機・操作画面 | [haru27_hardware](ros2/haru27_hardware)、[haru27_webgui](ros2/haru27_webgui) | [実機I/Oの試験](ros2/haru27_hardware/test)、[帯域試験](ros2/haru27_webgui/test/test_bandwidth.py)、[手動・自動の切り替え](ros2/haru27_webgui/test/test_live.py) |

[CI](.github/workflows/test.yml) は `main` への push と `main` 宛ての PR でイメージをビルドし、標準試合の `POSSESSION` と回帰テストの成功を確認する。`HARU_AUDIT=0` で実行すると [MatchAudit](ros2/haru27_sim/src/match_audit.hpp) を生成せず、機体の判定を `SENSOR_COMPLETE` として出力する。評価用の真値ログは制御に戻さない。審判付きの比較試験に限り、`HARU_ODOMETRY=ground_truth` で真値走行も選べる。
