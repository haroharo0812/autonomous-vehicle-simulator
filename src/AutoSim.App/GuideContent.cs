namespace AutoSim.App;

/// <summary>解説タブの本文。各項目の末尾に、根拠にした公式ドキュメント等を示す。</summary>
public static class GuideContent
{
    public sealed record Topic(string Group, string Title, string Body);

    public static readonly Topic[] Topics =
    [
        new("はじめに", "このシミュレーターの全体像", """
        ■ 何を模擬しているか
        ・ドローン(450mm 級クアッドコプター、4S LiPo)… PX4 と同じ「位置→速度→姿勢→角速度」のカスケード制御とミッション飛行
        ・ラジコンカー(1/10 スケール、2S LiPo、ステアリングサーボ+ESC)… ArduPilot Rover と同じ考え方の自律走行
        ・両機の協調 … ドローンが上空から見つけた障害物を、ローバーの地図へ送って先回りで迂回させる

        ■ 1 ステップの流れ(400Hz = 2.5ms ごと)
          センサー(IMU・GPS・気圧・LiDAR)→ 推定器(カルマンフィルタ)→ 誘導(モード・ミッション・経路)
          → 制御(PID・Pure Pursuit)→ アクチュエーター(モーター・サーボ)→ 物理(運動方程式・風・衝突)

        ■ 座標系
        ・内部は NED(x=北, y=東, z=下)。PX4 / ArduPilot の内部表現と同じです。高度は「-z」。
        ・角度は「北=0°、時計回りが正」。ロールは右翼下げ、ピッチは機首上げが正(航空の慣習)。
        ・機体座標は FRD(x=前, y=右, z=下)。

        ■ 画面の見方
        ・地図: ホイールで拡大縮小、右ドラッグで移動、左クリックでウェイポイント追加(右の『追加先』で機体を選択)。
        ・計器: 地上局ソフトの HUD にあたる画面。黄色の破線は「制御器が狙っている姿勢」。
        ・グラフ: 目標(破線)と実際(実線)を比べると、制御の良し悪しが分かります。
        ・制御ブロック: 各ブロックの中の数字が、その瞬間に流れている値です。
        ・MAVLink: 実機が地上局へ送るのと同じ形式のバイト列を生成しています。
        """),

        new("ドローン", "マルチコプターが飛ぶ原理と Quad X 配置", """
        ■ 4 つのプロペラだけで 6 自由度を動かす
        ・上下 … 4 つ全部の推力を増減(合計推力)
        ・ロール(左右の傾き)… 右の 2 つと左の 2 つの推力差
        ・ピッチ(前後の傾き)… 前の 2 つと後ろの 2 つの推力差
        ・ヨー(水平回転)… 回転方向が逆のペアの「反トルク」の差。CCW(上から見て反時計回り)のプロペラを強めると、
          反作用で機体は時計回りに回る。
        ・前後左右の移動 … 機体を傾けて推力ベクトルを斜めにすることで生まれる。つまり「位置を動かすには、まず傾ける」。

        ■ Quad X のモーター番号(ArduPilot / PX4 共通)
          M1 右前・CCW   M2 左後・CCW   M3 左前・CW   M4 右後・CW
          ArduPilot のソースコード(AP_MotorsMatrix.cpp)では、M1=45°/CCW、M2=-135°/CCW、M3=-45°/CW、M4=135°/CW と定義されています。
          計器タブのモーターバーと地図上のプロペラの濃さが、各モーターの出力です。

        ■ このシミュレーターの機体値
          質量 1.5kg・アーム長 225mm・1 モーター最大推力 8.5N(推力重量比 ≒ 2.3)・ホバリングスロットル ≒ 43%。
          モーターの応答は時定数 30ms の一次遅れ。推力はスロットル指令に比例(PX4 の THR_MDL_FAC=0 相当)として簡略化しています。

        出典: ArduPilot Connect ESCs and Motors / AP_MotorsMatrix.cpp
        """),

        new("ドローン", "カスケード PID 制御(PX4 の構成)", """
        ■ 4 段の入れ子
          ① 位置ループ(P 制御)… 位置の誤差 → 速度の目標
          ② 速度ループ(PID 制御)… 速度の誤差 → 加速度の目標 → 傾きの目標と合計推力に変換
          ③ 姿勢ループ(P 制御)… 角度の誤差 → 角速度の目標
          ④ 角速度ループ(PID 制御)… 角速度の誤差 → トルク → ミキサー → 各モーター
        PX4 公式の「Controller Diagrams」と同じ構成です(PX4 の姿勢ループはクォータニオンで計算)。

        ■ なぜ入れ子にするのか
        ・内側ほど速く(本シミュレーターは内側 400Hz・外側 50Hz)、外側は内側が「ほぼ指令どおり動く」前提で設計できる。
        ・内側から順に調整する(角速度 → 姿勢 → 速度 → 位置)のが定石。PX4 のチューニングガイドも
          「Rate Controller → Attitude Controller → …」の順を示しています。

        ■ PID の各項
          P(比例)… 誤差に比例。大きいほど速く反応するが、上げすぎると振動。
          I(積分)… 誤差の蓄積。風や重心ずれなど「ずっと続く外乱」を打ち消す。飽和中は積分を止める(アンチワインドアップ)。
          D(微分)… 変化の速さに逆らうブレーキ。雑音を拾うのでローパスフィルタを掛け、目標ではなく測定値を微分する。

        ■ 試してみること(⑤自由演習+操作タブのゲイン)
        ・位置 P を 2.5 に → 速く収束するが行き過ぎ(オーバーシュート)が出る
        ・姿勢 P を 2.0 に → グラフのロール/ピッチ実測が目標に遅れて付いていく
        ・角速度 P を 40 に → モーター遅れとの組み合わせで細かい振動が出る

        ■ ゲインの数値について
          本シミュレーターのゲインは物理単位(角加速度・トルク等)で設計した値で、PX4 実機のパラメーター(MC_ROLLRATE_P 等)とは
          正規化の仕方が違うため、数値をそのまま実機へ移すことはできません。

        出典: PX4 Controller Diagrams / PX4 Multicopter PID Tuning Guide
        """),

        new("ドローン", "ミキサー(制御割当)と飽和", """
        ■ 役割
          「合計推力 T と 3 軸トルク(τx, τy, τz)」→「4 モーターの推力」への変換。Quad X では
            Ti = T/4 − τx/(4a)·sign(yi) + τy/(4a)·sign(xi) + τz/(4kM)·回転方向i      (a = アーム長/√2)
        ■ 飽和
          どれかのモーターが 0% 未満/100% 超になると、指令どおりのトルクは出せません。
          本シミュレーターはまずヨーを削り(ロール・ピッチを優先)、それでも足りなければ全体を上下にずらします。
          強風シナリオで制御ブロック図の⑥に「飽和」が出るか観察してください。
          PX4 のドキュメントでも、制御割当で正規化 ±1 に飽和させ、推力は優先順位を付けて配分すると説明されています。
        ■ 故障注入「モーター1 故障」
          推力もトルクも作れない状態になり、角速度ループが追いつかず回転 → 反転 → 墜落検知でモーター停止します。
          (実機の 4 発機も基本的には同じで、6 発以上の機体や特別な制御でないと 1 発故障からは回復できません)
        """),

        new("ドローン", "状態推定(カルマンフィルタ)", """
        ■ なぜ必要か
          GPS は 10Hz 程度で遅く、誤差もある。IMU(加速度)は速いが、積分すると誤差がどんどん溜まる。
          両方の長所を組み合わせるのがカルマンフィルタです。
        ■ 本シミュレーターの推定器(1 軸あたり 状態 = 位置・速度)
          予測: IMU の加速度で 400Hz ごとに位置・速度を進め、不確かさ(共分散)を増やす
          補正: GPS(10Hz)・気圧高度(20Hz)が来たら、不確かさの比率で重み付けして修正し、不確かさを減らす
          検定: イノベーション(観測 − 予測)が大きすぎる観測は棄却。検定比 = 誤差² /(ゲート² × 予測分散)が 1 を超えたら捨てる。
        ■ 実機の EKF2(PX4)との関係
          PX4 の EKF2 は姿勢・速度・位置・センサーバイアス・地磁気・風などを含む約 24 状態の拡張カルマンフィルタで、
          遅延した観測を扱う「遅延融合」や、観測ごとのイノベーション検定を行います。本シミュレーターはその骨格だけを
          線形・軸独立で再現したものです(姿勢は推定せず、真値に微小雑音を加えて使用)。
        ■ 試してみること
        ・『GPS 精度低下』… マルチパスによる 15m の位置ジャンプが時々混ざる → 計器タブの「棄却」回数が増え、推定位置は飛ばない
        ・『GPS 喪失』… 推定σ(グラフの破線)が時間とともに急拡大 → 5m を超えると位置推定破綻として LAND。
          水平の位置保持ができないので、着陸中に風下へ流されます。
        ・アーム前チェックは PX4 EKF2 の GPS 品質条件(EPH < 3m・衛星 6 以上など)に倣っています。精度低下中はアームできません。

        出典: PX4 Using the ECL EKF
        """),

        new("ドローン", "フライトモード(PX4 / ArduPilot の対応)", """
        本シミュレーターのドローンは PX4 の呼び方を使います。ArduPilot Copter の近いモードを併記します。

          本シミュ(PX4)     ArduPilot Copter      内容
          ───────────────────────────────────────
          TAKEOFF           (Auto の TAKEOFF)     指定高度まで垂直上昇
          HOLD              Loiter / Brake        その場で位置・高度を保持
          MISSION           Auto                  ミッション(MAV_CMD の列)を順に実行
          RETURN            RTL                   帰還高度へ上昇 → ホーム上空 → 降下 → 着陸
          LAND              Land                  その場で降下・着陸検知でディスアーム

        ArduPilot の公式ページでは、初心者は Stabilize → Alt Hold → Loiter → RTL → Auto の順に慣れていくことが勧められています。
        Stabilize / Alt Hold は GPS を使わない手動系のモードで、本シミュレーターには含めていません(自動制御の学習に絞るため)。

        ■ RETURN の手順と高度
          PX4 の RTL_RETURN_ALT の既定値は 60m、RTL_DESCEND_ALT は 10m(公式 Safety ページ)。
          演習場が狭いので、本シミュレーターの帰還高度は 30m にしています(10m まで降下してから着陸する流れは同じ)。

        出典: ArduPilot Flight Modes / PX4 Safety Configuration
        """),

        new("ドローン", "フェイルセーフ", """
        ■ 本シミュレーターの判定値(ドローン = PX4 既定値に合わせた)
          電池 残量 20% … 警告(BAT_LOW_THR)
          電池 残量 10% … RETURN(BAT_CRIT_THR、COM_LOW_BAT_ACT=3 の動作)
          電池 残量  5% … LAND(BAT_EMERGEN_THR)
          RC 信号 0.5 秒途絶 … RETURN(COM_RC_LOSS_T 0.5s、NAV_RCL_ACT=3 Return)。地上なら即ディスアーム
          ジオフェンス逸脱 … RETURN(本シナリオの設定。PX4 の GF_MAX_HOR_DIST 既定は 0 = 無効)
          位置推定の破綻(水平σ > 5m)… LAND(本シミュレーター独自の閾値)
        ■ 優先順位
          PX4 は複数のフェイルセーフが同時に起きたとき最も重い動作を選びます。本シミュレーターも
          「警告 < RETURN < LAND」の順で重い方へだけ移り、軽い方には戻しません。
        ■ ArduPilot の場合(ローバーの電池・RC で採用)
          BATT_LOW_VOLT(電圧閾値)を BATT_LOW_TIMER 秒(既定 10 秒)下回り続けたら BATT_FS_LOW_ACT を実行。
          Copter の RC フェイルセーフは RC_FS_TIMEOUT(既定 1 秒)で発動し、着陸済みなら即ディスアーム。
          ローバーは 2S なので BATT_LOW_VOLT = 7.0V(3.5V/セル)・10 秒で RTL、RC 喪失 1.5 秒で HOLD に設定しています
          (この 2 つの動作の選び方は本シミュレーターの設定で、Rover の既定値ではありません)。

        出典: PX4 Safety Configuration / ArduPilot Battery Failsafe / ArduPilot Radio Failsafe / ArduPilot Failsafe 一覧
        """),

        new("ドローン", "GNSS(GPS)と RTK", """
        ■ 精度の指標
          EPH / EPV … 水平・垂直の推定誤差(m)。MAVLink の GPS_RAW_INT では cm 単位の整数で送る。
          衛星数 … 少ないと幾何学的に精度が落ちる。fix_type … 0/1=なし、3=3D Fix、5=RTK Float、6=RTK Fixed。
        ■ 本シミュレーターの誤差モデル
          誤差 = ゆっくり変わるバイアス(時定数 30 秒)+ 白色雑音。単独測位のドローンは EPH 0.8m 程度。
          精度低下では EPH 4.5m・衛星 5・時々 15m のマルチパス・ジャンプ。
        ■ RTK
          基準局の補正情報を使って cm 級にする方式で、地上ロボットや測量ドローンで広く使われます。
          本シミュレーターのローバーは RTK Fixed(EPH 5cm)としています。車体半径 + 余裕 0.9m で障害物を避ける設計なので、
          単独測位の 1m 級誤差では余裕を食いつぶしてしまうためです。
        """),

        new("ラジコンカー", "車の運動モデル(自転車モデル)", """
        ■ アッカーマン操舵
          前輪を切って曲がる普通の車の操舵。4 輪を「前 1 輪・後 1 輪」に縮めた『自転車モデル』で近似するのが定石です。
            dN/dt = v·cosψ    dE/dt = v·sinψ    dψ/dt = v / L · tanδ      (L = ホイールベース 0.33m、δ = 舵角)
        ■ 物理的な限界
          横加速度 v²κ がタイヤの摩擦限界 μg(μ=0.8 → 約 7.8m/s²)を超えると曲がり切れず外へ膨らむ(アンダーステア)。
          本シミュレーターではヨーレートを μg/v で頭打ちにし、計器に「横滑り」と表示します。
        ■ アクチュエーター
          ステアリングサーボ … 最大 ±28°、速度 500°/s(一般的なデジタルサーボの 0.1 秒/60° 前後に相当)
          ESC+モーター … スロットル 100% で 4.5m/s²、速度に比例する抵抗と転がり抵抗。負のスロットルはブレーキ/後退。
        """),

        new("ラジコンカー", "Pure Pursuit(純追跡)", """
        ■ 考え方(Coulter, CMU-RI-TR-92-01, 1992)
          経路上で「前方 Ld メートル先の点(注視点)」を決め、そこへ到達する円弧を描くよう舵を切る。
          注視点の車両座標での横ずれを x とすると、通るべき円弧の曲率は
              κ = 2x / Ld²
          自転車モデルの舵角は δ = atan(L·κ)。地図の黄色い点が注視点、薄い円が注視距離です。
        ■ 注視距離 Ld の効き方
          短い … 経路にぴったり沿うが、速いと蛇行しやすい
          長い … 滑らかだが、角を内側へショートカットする(コーナーで XTE が増える)
          本シミュレーターは Ld = 0.6·v + 1.5(1.5〜6m)と、速度に応じて伸ばしています。操作タブで変えて XTE グラフを比べてください。
        ■ 速度計画
          巡航 3m/s。曲率が大きいところは横加速度 3m/s² を超えないよう v ≤ √(a/|κ|) に落とし、
          最後のウェイポイント手前は √(2·1.5·距離) で減速します。

        ■ ArduPilot Rover との違い
          ArduPilot Rover 4.3 以降は S カーブで位置・速度の目標軌道を作り、位置制御器で追従する方式です(公式 Navigation Tuning)。
          本シミュレーターは学習用に、仕組みが単純で幾何学的に理解しやすい Pure Pursuit を採用しています。

        出典: Coulter (1992) Implementation of the Pure Pursuit Path Tracking Algorithm / ArduPilot Rover Navigation Tuning
        """),

        new("ラジコンカー", "占有格子地図と A* 経路計画", """
        ■ 占有格子(Occupancy Grid)
          演習場を 0.5m 四方のセルに分け、障害物があるセルを塗る。
          検出点そのものではなく「車体半径+安全余裕(0.9m)」だけ太らせて(膨張・インフレーション)登録するので、
          計画のときは車体を点として扱えます。地図の色: 灰=事前に知っている建物、橙=LiDAR で見つけた、紫=ドローンから受信。
        ■ A*(エースター)探索
          スタートから 8 近傍へ広げながら「ここまでのコスト + ゴールまでの見積もり(ヒューリスティック)」が小さい順に調べる。
          見積もりが実際より大きくならない(許容的な)限り最短経路が見つかります。本シミュレーターはオクタイル距離を使用。
          見つかった格子の折れ線は、見通しが通る点を飛ばして間引きます(平滑化)。
        ■ 再計画
          LiDAR やドローンの情報で地図が更新され、残りの経路が塞がれたら、その場から計画し直します。
          未知の場所は『空いている』と楽観的に仮定するので、進むにつれて何度も再計画が起こるのが普通です。
        ■ ArduPilot の回避機能との比較
          ArduPilot には BendyRuler(周囲の方位を探って空いている方へ曲がる局所回避)と Dijkstra(フェンス・既知障害物を使った経路計画)
          があります。BendyRuler の OA_BR_LOOKAHEAD は 5m 程度、OA_MARGIN_MAX は 2m 程度が目安と説明されています。

        出典: ArduPilot BendyRuler
        """),

        new("ラジコンカー", "LiDAR と緊急停止", """
        ■ 本シミュレーターの LiDAR
          水平 360°・5° 刻み 72 本・最大 12m・10Hz・測距雑音 ±2cm の 2D スキャナ(小型ローバーで一般的な仕様を想定)。
          72 本 = MAVLink の OBSTACLE_DISTANCE メッセージの distances 配列(72 要素)とちょうど同じ本数で、
          MAVLink タブでは実際にこのメッセージを組み立てて送っています(cm 単位・未検出は max_distance+1)。
        ■ 前方の空き
          今の舵角で進む円弧の上(車幅の帯)にある点だけで前方の空きを測り、
            速度 ≤ √(2 × 3m/s² × (空き − 0.5m))  … 止まり切れる速度まで落とす
            空き < 0.4m … 緊急停止
          障害物から 1.6m 以内は徐行(1.2m/s)。2 秒以上動けなければ少し後退して再計画します。
        ■ 故障注入『LiDAR 故障』
          近接センサーが使えないと回避できないので、自律走行中なら HOLD に移ります。
        """),

        new("ラジコンカー", "PWM・ESC・サーボ", """
        ■ RC の PWM 信号
          パルス幅で値を表す。1000〜2000µs が一般的な範囲で、ArduPilot の出力既定は SERVOx_MIN=1100 / TRIM=1500 / MAX=1900µs。
          Rover・Plane の更新周期は既定 50Hz(SERVO_RATE)。デジタルサーボなら 100〜400Hz も使えます。
        ■ 本シミュレーターの割り当て
          CH1 = ステアリングサーボ(1500 が直進)、CH3 = ESC(1500 が停止、上が前進、下がブレーキ/後退)。
          ドローンの ESC は 1000(停止)〜2000µs で表示しています(ディスアーム時は 900)。
          計器タブと MAVLink の SERVO_OUTPUT_RAW で、制御器の出力が最終的にこの数値になる様子を確認できます。
        ■ 実機の注意(公式ドキュメントより)
          フライトコントローラーはサーボに電源を供給できないので、5V を出せる BEC か ESC から給電する必要があります。

        出典: ArduPilot Servo
        """),

        new("通信", "MAVLink 2 の仕組み", """
        ■ フレーム構造(MAVLink 2)
          [0] 0xFD(開始)  [1] ペイロード長  [2] incompat_flags  [3] compat_flags  [4] シーケンス番号
          [5] システム ID  [6] コンポーネント ID  [7..9] メッセージ ID(24bit、リトルエンディアン)
          [10..] ペイロード(末尾の 0 は切り詰め。ただし先頭 1 バイトは残す)  最後 2 バイト = CRC
        ■ CRC と CRC_EXTRA
          CRC-16/MCRF4XX を「開始バイトを除くヘッダー+ペイロード」に掛け、最後にメッセージごとの CRC_EXTRA を 1 バイト加えます。
          CRC_EXTRA はメッセージ定義(名前・型・並び)から計算される値で、送受信側の定義が食い違うと CRC が合わずに捨てられます。
          本シミュレーターの CRC_EXTRA とフィールドの並び(ワイヤ順 = 型サイズの大きい順)は、
          公式 Python 実装 pymavlink 2.4.50 の common 方言と突き合わせて確認しました。
        ■ 本シミュレーターが送るメッセージ
          HEARTBEAT(0) 1Hz … 機体種別(2=クアッド/10=地上車)、オートパイロット(12=PX4/3=ArduPilot)、アーム状態、custom_mode
          SYS_STATUS(1) … 電圧 mV・電流 10mA 単位・残量 %
          GPS_RAW_INT(24) … 緯度経度 ×10⁷、EPH/EPV cm、fix_type、衛星数
          ATTITUDE(30) 10Hz … ロール・ピッチ・ヨー(rad)と角速度
          GLOBAL_POSITION_INT(33) 5Hz … 推定位置(緯度経度 ×10⁷、高度 mm、速度 cm/s)
          SERVO_OUTPUT_RAW(36) … モーター・サーボの PWM
          MISSION_CURRENT(42) … 実行中のミッション項目番号
          VFR_HUD(74) … 対気・対地速度、高度、上昇率、方位、スロットル %
          OBSTACLE_DISTANCE(330) … LiDAR の 72 方位の距離
          STATUSTEXT(253) … イベントログの文(50 バイトまで。日本語は 1 文字 3 バイト)
        ■ custom_mode
          PX4 は「main_mode << 16 | sub_mode << 24」(例: AUTO=4 / MISSION=4)、ArduPilot Rover はモード番号(HOLD=4・AUTO=10・RTL=11)。
          同じ HEARTBEAT でも、オートパイロットの種類によって custom_mode の読み方が違う点に注意。

        出典: MAVLink Common Message Set / MAVLink Serialization
        """),

        new("協調", "ドローン×ローバーの協調", """
        ■ シナリオ③の仕組み
          1. ドローンがローバーの予定経路の上空 25m を先行して飛ぶ
          2. 下向きカメラ(画角 70°)の撮影範囲 = 半径 h·tan(35°) ≒ 17.5m に入った障害物を検出
          3. 自分の推定位置の誤差と画像処理の誤差(σ0.3m)を含んだ位置で、共有地図へ送信(遅延 0.3 秒)
          4. ローバーは受け取った障害物を占有格子に載せ、残りの経路が塞がれていれば即座に再計画
        ■ ②との比較で見えること
          LiDAR(12m)だけだと、壁の手前まで行ってから迂回を探すので、行き止まりで引き返したり急ブレーキしたりします。
          上空からの情報があると、障害物に近づく前に遠回りを選べます。「見通しの差」が協調の価値です。
        ■ 実システムで考えること(本シミュレーターでは簡略化)
          ・座標の基準合わせ(両機の位置推定の誤差がそのまま地図のずれになる)
          ・通信の遅延・欠落、データ形式(MAVLink や ROS 2 のトピック等)
          ・画像からの障害物検出の誤検出・見逃し(本シミュレーターは撮影範囲に入れば必ず検出)
        """),

        new("法規制", "日本の法規制(航空法・電波法・道路交通法)", """
        ※ 学習用の要約です。実際に飛ばす・走らせるときは必ず各省庁の最新情報を確認してください。

        ■ 航空法(国土交通省「無人航空機の飛行ルール」)
          ・100g 以上の機体は登録が必要。
          ・許可が必要な空域: 空港等の周辺、地表・水面から 150m 以上、人口集中地区(DID)の上空、緊急用務空域。
          ・承認が必要な方法: 夜間飛行、目視外飛行、人・物件から 30m 未満、催し場所の上空、危険物の輸送、物件の投下。
          ・アルコール・薬物の影響下での飛行禁止、飛行前点検の実施 など。
          本シミュレーターのジオフェンス(水平 90m・高度上限)は、こうした制限を機体側で守らせる仕組みの一例です。

        ■ 電波法(総務省)
          ・技適マークのある 2.4GHz 帯小電力データ通信(一般的な RC 送受信機・Wi-Fi)は免許不要。
          ・無人移動体画像伝送システム(2.4GHz 帯の一部・5.7GHz 帯等)は無線局の免許と、
            第三級陸上特殊無線技士以上の資格が必要とされています。
          ・海外製の送信機・映像伝送機は技適が無いと国内で使えないことがあります。

        ■ 道路交通法(ローバーを公道で走らせる場合)
          ・2023 年 4 月施行の改正で「遠隔操作型小型車」(長さ 120cm・幅 70cm・高さ 120cm 以下、時速 6km 以下、
            非常停止装置付き 等)が定義され、遠隔操作で公道を通行させるには公安委員会への届出が必要
            (通行開始の 1 週間前まで)。通行させる者は歩行者として扱われます。
          ・本シミュレーターの 1/10 RC カー(最高 9m/s 程度)は該当せず、私有地・演習場での走行を想定しています。

        出典: 国土交通省 無人航空機の飛行ルール / 総務省 電波利用ポータル(ドローン等に用いられる無線設備)/ 警察庁 遠隔操作型小型車の概要
        """),

        new("はじめに", "シミュレーターの簡略化(実機との違い)", """
        学習のために簡略化している点です。「実機ならどうなるか」を考えるきっかけにしてください。
          ・姿勢は推定せず、真値に微小な雑音を加えて使う(実機は IMU と地磁気から姿勢も推定)
          ・推定器は軸ごとに独立した線形カルマンフィルタ(実機は 20 数状態の拡張カルマンフィルタ)
          ・ESC の推力はスロットルに比例(実機は回転数²に比例し、電圧低下でも変わる)
          ・プロペラの地面効果・ブレードフラッピング・機体の空力は線形+二次の抵抗だけ
          ・ローバーはキネマティック自転車モデル(タイヤのスリップ角・荷重移動は無視、摩擦限界でヨーレートを頭打ち)
          ・ドローンのカメラは撮影範囲内の障害物を必ず検出(誤検出・見逃しなし)
          ・ドローンは障害物回避をしない(高さで避ける前提。ミッションを建物より高く設定)
          ・通信(RC・テレメトリ)は届くか届かないかの 2 値。MAVLink は生成して表示するだけで送受信はしない
          ・ゲインの数値は本シミュレーターの機体向けで、PX4 / ArduPilot のパラメーター値とは単位が異なる
        """),

        new("出典", "出典一覧(確認日 2026-10-06)", """
        PX4
          Controller Diagrams                  https://docs.px4.io/main/en/flight_stack/controller_diagrams.html
          Multicopter PID Tuning Guide         https://docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html
          Safety Configuration(フェイルセーフ) https://docs.px4.io/main/en/config/safety.html
          Using the ECL EKF(EKF2)             https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf.html
        ArduPilot
          Copter Flight Modes                  https://ardupilot.org/copter/docs/flight-modes.html
          Copter Failsafe 一覧                 https://ardupilot.org/copter/docs/failsafe-landing-page.html
          Battery Failsafe                     https://ardupilot.org/copter/docs/failsafe-battery.html
          Radio Failsafe                       https://ardupilot.org/copter/docs/radio-failsafe.html
          Connect ESCs and Motors              https://ardupilot.org/copter/docs/connect-escs-and-motors.html
          AP_MotorsMatrix.cpp(Quad X 定義)   https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Motors/AP_MotorsMatrix.cpp
          Rover Control Modes                  https://ardupilot.org/rover/docs/rover-control-modes.html
          Rover Navigation Tuning              https://ardupilot.org/rover/docs/rover-tuning-navigation.html
          Servo(PWM 出力)                    https://ardupilot.org/rover/docs/common-servo.html
          BendyRuler 障害物回避                https://ardupilot.org/rover/docs/common-oa-bendyruler.html
        MAVLink
          Common Message Set                   https://mavlink.io/en/messages/common.html
          Serialization(フレーム・CRC)       https://mavlink.io/en/guide/serialization.html
          pymavlink 2.4.50(CRC_EXTRA の突合に使用) https://pypi.org/project/pymavlink/
        論文
          R. C. Coulter, Implementation of the Pure Pursuit Path Tracking Algorithm, CMU-RI-TR-92-01, 1992
                                               https://publications.ri.cmu.edu/implementation-of-the-pure-pursuit-path-tracking-algorithm/
        日本の法規制
          国土交通省 無人航空機の飛行ルール   https://www.mlit.go.jp/koku/koku_fr10_000041.html
          総務省 ドローン等に用いられる無線設備 https://www.tele.soumu.go.jp/j/sys/others/drone/
          警察庁 遠隔操作型小型車の概要       https://www.npa.go.jp/bureau/traffic/selfdriving/roadtesting/enkakusousakogatashanogaiyou2.pdf

        ※ 総務省のページは自動取得が拒否されたため、検索結果と国交省資料で内容を確認しています。
        ※ PX4 の制御ゲイン既定値(MC_ROLLRATE_P 等)はパラメーターリファレンスから取得できなかったため、本シミュレーターでは引用していません。
        """),
    ];
}
