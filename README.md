# ラジコンカー × ドローン 自動制御シミュレーター

ドローン(クアッドコプター)とラジコンカー(1/10 スケールのローバー)の **自動制御の仕組みを画面で動かしながら学ぶ** ための Windows Forms アプリです。
PX4 / ArduPilot の公式ドキュメント、MAVLink 仕様、Pure Pursuit の原論文などを根拠に、実機のフライトコントローラーと同じ構成で作っています。

![ミッション飛行](docs/screenshots/01_ドローン_ミッション飛行_操作.png)

## 起動

- デスクトップのショートカット「ラジコンカー×ドローン 自動制御シミュレーター」、または `起動.cmd`
- 必要なもの: .NET 10 デスクトップランタイム(Windows 11)。外部パッケージ・DB は不要です。
- ソースから: `dotnet run --project src/AutoSim.App`

## 何が学べるか

| 分野 | 内容 | 主な画面 |
|---|---|---|
| ドローンの制御 | 位置(P)→速度(PID)→姿勢(P)→角速度(PID)→ミキサーの **カスケード制御**(PX4 と同じ構成)。内側 400Hz・外側 50Hz | 制御ブロック図・グラフ・計器 |
| モーター配置 | Quad X(M1 右前 CCW / M2 左後 CCW / M3 左前 CW / M4 右後 CW)と反トルクによるヨー、ミキサーの飽和 | 計器・制御ブロック図 |
| 状態推定 | IMU で予測し GPS・気圧で補正するカルマンフィルタ。イノベーション検定で GPS の外れ値を棄却 | グラフ(推定精度)・計器 |
| ミッション | MAV_CMD(TAKEOFF / WAYPOINT / RETURN_TO_LAUNCH / LAND)の列を順に実行 | 地図・イベントログ |
| フェイルセーフ | 電池 20/10/5%・RC 喪失 0.5 秒(PX4 既定値)、ジオフェンス、GPS 喪失 → 推定破綻 → LAND、モーター故障 → 墜落検知 | 操作(故障注入) |
| ラジコンカー | 自転車モデル(アッカーマン操舵)、摩擦限界による横滑り、サーボ・ESC の PWM(1100/1500/1900µs) | 計器 |
| 経路追従 | **Pure Pursuit**(κ = 2x/Ld²、Coulter 1992)と速度計画(横加速度制限) | グラフ(XTE・舵角・曲率) |
| 経路計画 | 占有格子+膨張+**A\***。LiDAR で未知障害物を見つけたら再計画 | 地図 |
| 協調 | ドローンの上空カメラで見つけた障害物をローバーの地図へ共有 → LiDAR 圏外から迂回 | 地図・制御ブロック図 |
| 通信 | **MAVLink 2** のフレームを実際に組み立て(HEARTBEAT / ATTITUDE / GLOBAL_POSITION_INT / OBSTACLE_DISTANCE など 10 種)、バイト単位で解説 | MAVLink |
| 法規制 | 航空法(飛行ルール)・電波法・道路交通法(遠隔操作型小型車)の要点 | 解説 |

## シナリオ

1. **ドローン: 自動ミッション飛行** — 離陸 → 4 WP → RTL → 着陸。西風 3m/s
2. **ラジコンカー: 未知障害物の回避走行** — 地図に無いフェンス・コーンを LiDAR で発見して A* で再計画
3. **協調: ドローン先行偵察 → ローバー事前回避** — 上空 25m からの撮影で壁を先に見つけ、ローバーは LiDAR で見える前に迂回
4. **フェイルセーフ演習: 強風・ジオフェンス** — 西風 8m/s(突風)、フェンス逸脱で自動 RETURN。故障注入も
5. **自由演習** — 地図クリックでウェイポイントを作り、ゲインや環境を変えて試す

ツールバーの「▶ 開始」でシナリオの自動操作が始まります。速度は ×0.25〜×8。

## 操作

- 地図: ホイール = 拡大縮小 / 右ドラッグ = 移動 / 左クリック = ウェイポイント追加(右クリック = 最後の点を削除)
- 操作タブ: ARM・離陸・MISSION・HOLD・RETURN・LAND、ローバーの AUTO・HOLD・RTL、風・GPS・RC・電池・モーター・LiDAR の故障注入、制御ゲインの変更
- 地図の色: 灰の破線 = ローバーが知らない障害物 / 橙 = LiDAR で検出 / 紫 = ドローンから受信 / 緑線 = A* の経路 / 黄点 = Pure Pursuit の注視点 / 点線の円 = 推定位置の 2σ

## 画面

| | |
|---|---|
| ![計器](docs/screenshots/02_ドローン_計器.png) | ![グラフ](docs/screenshots/03_ドローン_カスケード制御グラフ.png) |
| ![制御ブロック図](docs/screenshots/04_制御ブロック図.png) | ![LiDAR回避](docs/screenshots/05_ローバー_LiDAR回避_計器.png) |
| ![Pure Pursuit](docs/screenshots/06_ローバー_PurePursuitグラフ.png) | ![協調](docs/screenshots/07_協調_ドローン先行偵察.png) |
| ![MAVLink](docs/screenshots/08_MAVLink_フレーム解析.png) | ![フェイルセーフ](docs/screenshots/09_フェイルセーフ_ジオフェンス.png) |
| ![GPS喪失](docs/screenshots/10_GPS喪失_推定破綻.png) | ![解説](docs/screenshots/11_解説_PurePursuit.png) |

`dist\AutoSim.exe --shots <出力先>` で上の 11 枚を自動撮影できます。`--scenario coop-scout` のように起動シナリオも指定できます。

## 構成

```
src/AutoSim.Core   物理・制御・推定・計画・MAVLink(UI 非依存。テスト対象)
  Quadcopter / QuadController   機体の運動方程式、4 段カスケード制御とミキサー
  DroneAutopilot                モード・ミッション・フェイルセーフ(PX4 流儀)
  Rover / RoverAutopilot        自転車モデル、Pure Pursuit・速度 PID・LiDAR・フェイルセーフ(ArduPilot Rover 流儀)
  GridPlanner                   占有格子と A*
  Estimator / Sensors           カルマンフィルタ、GPS(RTK)・気圧・IMU・2D LiDAR
  Mavlink                       MAVLink 2 の組立・解析(CRC-16/MCRF4XX + CRC_EXTRA)
  Simulation / Scenarios        400Hz 固定刻みの実行、協調、テレメトリ、記録
src/AutoSim.App    WinForms(地図・計器・グラフ・制御ブロック図・MAVLink・解説)。描画は GDI+ の単純図形のみ
tests/AutoSim.Tests  xUnit 45 件
tools/make_icon.py   アイコン生成(Pillow)
```

## 検証

- `dotnet test` … 45 件すべて合格
  - MAVLink: HEARTBEAT・ATTITUDE(末尾ゼロ切り詰め込み)・SERVO_OUTPUT_RAW・STATUSTEXT のフレームが **pymavlink 2.4.50 の出力とバイト一致**、10 メッセージの CRC_EXTRA が一致、CRC-16/MCRF4XX のチェック値 0x6F91
  - 制御: ミキサーの符号(ヨー → CCW モーター、ロール正 → 左側、ピッチ正 → 前側)、離陸・高度保持、風の中での位置保持と風上への傾き、ミッション完遂と着陸
  - ローバー: 定常旋回半径 = L/tanδ、摩擦限界での横滑り、Pure Pursuit の曲率式と収束、A* の回避・到達不能判定、LiDAR 測距、未知障害物シナリオの完走、協調で LiDAR 圏外から再計画
  - フェイルセーフ: RC 喪失(0.5 秒で RETURN / 地上で即ディスアーム)、電池 20/10/5%、ジオフェンス、GPS 喪失 → LAND、マルチパス棄却、アーム前チェック、モーター故障、ローバーの RC 喪失・LiDAR 故障・低電圧 10 秒
  - 全シナリオが例外なく動き、同じシードなら同じ結果

## 実機との違い(簡略化)

姿勢は推定せず真値+微小雑音を使用 / 推定器は軸独立の線形カルマンフィルタ(実機は 20 数状態の EKF) / 推力はスロットルに比例 / ローバーはキネマティック自転車モデル / カメラは範囲内の障害物を必ず検出 / ドローンは障害物回避をしない / 通信は届くか届かないかの 2 値 / ゲインは本機体向けの物理単位で、PX4・ArduPilot のパラメーター値とは単位が異なる。詳しくはアプリの「解説 → シミュレーターの簡略化」。

## 出典(確認日 2026-10-06)

- PX4: [Controller Diagrams](https://docs.px4.io/main/en/flight_stack/controller_diagrams.html) / [Multicopter PID Tuning](https://docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html) / [Safety Configuration](https://docs.px4.io/main/en/config/safety.html) / [ECL EKF](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf.html)
- ArduPilot: [Copter Flight Modes](https://ardupilot.org/copter/docs/flight-modes.html) / [Failsafe](https://ardupilot.org/copter/docs/failsafe-landing-page.html) / [Battery Failsafe](https://ardupilot.org/copter/docs/failsafe-battery.html) / [Radio Failsafe](https://ardupilot.org/copter/docs/radio-failsafe.html) / [ESC と モーター](https://ardupilot.org/copter/docs/connect-escs-and-motors.html) / [AP_MotorsMatrix.cpp](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Motors/AP_MotorsMatrix.cpp) / [Rover Modes](https://ardupilot.org/rover/docs/rover-control-modes.html) / [Rover Navigation Tuning](https://ardupilot.org/rover/docs/rover-tuning-navigation.html) / [Servo](https://ardupilot.org/rover/docs/common-servo.html) / [BendyRuler](https://ardupilot.org/rover/docs/common-oa-bendyruler.html)
- MAVLink: [Common Messages](https://mavlink.io/en/messages/common.html) / [Serialization](https://mavlink.io/en/guide/serialization.html) / [pymavlink](https://pypi.org/project/pymavlink/)
- R. C. Coulter, [Implementation of the Pure Pursuit Path Tracking Algorithm](https://publications.ri.cmu.edu/implementation-of-the-pure-pursuit-path-tracking-algorithm/), CMU-RI-TR-92-01, 1992
- 国土交通省 [無人航空機の飛行ルール](https://www.mlit.go.jp/koku/koku_fr10_000041.html) / 総務省 [ドローン等に用いられる無線設備](https://www.tele.soumu.go.jp/j/sys/others/drone/) / 警察庁 [遠隔操作型小型車の概要](https://www.npa.go.jp/bureau/traffic/selfdriving/roadtesting/enkakusousakogatashanogaiyou2.pdf)

未確認の点: PX4 の制御ゲイン既定値(MC_ROLLRATE_P 等)はパラメーターリファレンスから取得できなかったため引用していません。総務省のページは自動取得が拒否されたため、検索結果と国交省資料で内容を確認しました。
