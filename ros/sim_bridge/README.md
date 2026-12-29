# sim_bridge

3隻の船のコードを、変えずにそのままGazeboの池で走らせるためのパッケージです。

船のノード(mode_manager、engineer、EKF、lookout、scalar_source、swarm_captain、helmsman)は実機と同じものが動きます。
違うのは`mcu_bridge`だけで、その場所に`sim_bridge`が入ります。ほかのパッケージには手を入れていません。

> この枝のこのパッケージは、AI(Claude)が書いたものです。

## 何がどこにあるか

| 知りたいこと | 見る場所 |
|---|---|
| 設定を変えたい | `config/default.yaml`。全部の値と、その根拠がここにある |
| 実機らしい誤差と個体差 | `config/real.yaml`。defaultの上に重ねる |
| 11/12の自律2回と比べる計画 | `config/plan_november.yaml`。同じ出発点から50本ずつ |
| センサー、推進器、LoRaをどう真似ているか | `src/sim_bridge.cpp`。上から順に、センサー、モーター、地上局、LoRa |
| 場の形も変えて試す計画 | `config/plan_fields.yaml`。60の場で5本ずつ |
| 番号から場を作るところ | `scripts/settings.py`の`random_field`。`field: {seed: 番号}`で使う |
| 船の形と水の抵抗 | `worlds/boat.sdf.in` |
| 1本だけ回す | `scripts/run_one.py` |
| たくさん回す | `scripts/run_batch.py`と、計画を書いたファイル(`config/plan_example.yaml`) |
| 進み具合を見る | `scripts/progress.py` |
| いつ「群れが落ち着いた」とするか | `scripts/settled.py`。`run: {until_settled: true}`で使う |
| 結果を表にする | `scripts/summarize.py` |
| 結果を小さなzipにして渡す | `scripts/pack.py` |
| 実機の走りがシムのばらつきの中に入るか | `scripts/compare_real.py`。判定のしかたはファイルの先頭にある |
| Gazeboとのつながりの確認 | `include/sim_bridge/link_check.hpp`と`scripts/motors.py` |
| PCが何本まで耐えるか | `scripts/bench.py` |
| 残ってしまった処理を片付ける | `scripts/cleanup.py` |

## 使い方

元の`~/ros2_ws`とは別の場所に置きます。同じパッケージ名が2つあると、どちらが動いているか分からなくなるためです。

```sh
source /opt/ros/jazzy/setup.bash
git clone -b gazebo-sim https://github.com/motokinakajima/ASEP-boat-sim.git ~/asep_sim_ws/src/ASEP-boat-sim
cd ~/asep_sim_ws
rosdep update
rosdep install --from-paths src --ignore-src -y --skip-keys "Eigen3 GeographicLib"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

`--skip-keys`は外さないでください。`lookout`と`mcu_bridge`の`package.xml`にある`Eigen3`と`GeographicLib`は、rosdepが知らない書き方です。
付けないとそこで止まり、**ほかのパッケージも1つも入りません**。この2つの中身は、`sim_bridge`と`swarm_captain`の`package.xml`から入ります。

`rosdep`を使わずに入れるなら、動かすときに要るのは次のものです。

```sh
sudo apt install ros-jazzy-robot-localization ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-sim \
  libeigen3-dev libgeographiclib-dev python3-yaml python3-numpy python3-matplotlib
```

ビルドできたら、次のように使います。

```sh
cd ~/asep_sim_ws/src/ASEP-boat-sim/ros/sim_bridge/scripts
python3 run_one.py --out ~/asep_sim_results/look --config real.yaml --gui     # 1本、画面つき
python3 bench.py --jobs 1 8 16 24                                        # 何本まで並べられるか
python3 run_batch.py --plan ../config/plan_example.yaml --out ~/asep_sim_results/first --jobs 16
python3 summarize.py ~/asep_sim_results/first
```

この枝が新しくなったときは、取り込んでからビルドし直します。古いままだと、実験のコマンドが始まる前に教えてくれます。

```sh
cd ~/asep_sim_ws/src/ASEP-boat-sim && git pull
cd ~/asep_sim_ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release && source install/setup.bash
```

進み具合は、別の端末から見ます。閉じても実験は止まりません。

```sh
source ~/asep_sim_ws/install/setup.bash
ros2 run sim_bridge progress.py
```

11/12の自律2回との比較は、次の3行です。`real_november.csv`は実機の記録なので、公開のこのリポジトリには入れていません。

```sh
python3 run_batch.py --plan ../config/plan_november.yaml --out ~/asep_sim_results/november_links --jobs 20
python3 pack.py ~/asep_sim_results/november_links
python3 compare_real.py ~/asep_sim_results/november_links.zip --real real_november.csv --out november.png
```

場の形も変えて試すときは、次の2行です。時間切れはなく、群れが落ち着いたら1本が終わります。長いので、渡す軌跡は5秒おきにして小さくします。

```sh
python3 run_batch.py --plan ../config/plan_fields.yaml --out ~/asep_sim_results/fields --jobs 20
python3 pack.py ~/asep_sim_results/fields 5
```

途中で止めたいときは、`run_batch.py`の端末でCtrl-C。同じコマンドをもう一度打つと、終わった分を飛ばして続きから始まります。
端末ごと閉じたりして、Gazeboやノードが残ってしまったときは、`python3 cleanup.py`がこのシミュの処理だけを探して止めます。

## つながりの確認

12/29に100本を同時に20本ずつ回したとき、67本で「モーターが効かない船」か「ほかの船に位置が届かない船」が出ました。
どのノードもエラーを出さず、計算も50 Hzで回っていたので、結果だけ見ても気づけません。原因は2つです。

- **Gazeboとの接続の合図が捨てられる。** Gazeboの通信は、つながったことを1回だけUDPで知らせ、届かなくても送り直しません。どの回も同じポートを使うので、同時にたくさん始めると合図が混み合い、OSが捨てます。捨てられた線は、その回の最後まで切れたままです。いまは回ごとにポートを分け、始める本数も絞っています。
- **発進の合図が一瞬しか出ない。** `mode_manager`が「ゲートを開けて」と言うのは0.1秒だけです。PCが忙しいと、読む前に次の「閉じたまま」で上書きされます。いまは`sim_bridge`が古い分も読み、発進するまで0.5秒ごとに押し直します。実機でも同じことは起こりえます。

直したうえで、毎回かならず確かめます。

1. 時計が動き出して1秒後と4秒後に、左右のモーターを0.05 Nで0.4秒ずつ押し、船が正しい側へ回るかを見ます。向きは0.3度ほど変わり、2回目でほぼ戻ります。
2. ほかの2隻からLoRaが届くかを見ます。走っている間も、5秒とぎれたら切れたとみなします。
3. 自律に切り替えたとき、本当に発進したかを見ます。
4. 終わったあと、船の動きから、両方のモーターが最後まで効いていたかを計算します(`scripts/motors.py`)。記録は1秒に10回、指令は50回なので、効いているモーターも40秒ほど「効いていない」ように見えることがたまにあります。切れたつながりは元に戻らないので、あとの時間で効いていれば問題なしとします。

どれかがだめなら、その回を捨てて**同じ種と同じ設定で**3回まで始め直します。何回目で成功したかと、前の回がだめだった理由は`run.json`の`tries`と`earlier_tries`に残り、だめだった回の記録は`failed_try_1`のようなフォルダに残ります。
3回ともだめなら失敗として数え、残りを続けます。同じコマンドをもう一度打つと、失敗した回だけやり直します。

`gz topic`などで中をのぞくときは、`GZ_PARTITION`に加えて`GZ_DISCOVERY_MSG_PORT`と`GZ_DISCOVERY_SRV_PORT`も、その回と同じ値にします。

## 船をどう実機に合わせたか

使ったのは、11/12の地上局のログに残っていた**手動操縦**の19区間(約18分)です。送った指令がすべて残っているので、
同じ指令をモデルに入れて、同じ速さと同じ旋回になるように値を決めました。
自律の2回は、あとで手法を比べるために一切使っていません。

| 値 | 決め方 |
|---|---|
| 推力 3.1 N (1基、全開) | 加速の鈍さと旋回の始まりの鈍さから。重さ9.07 kgと、CADから計算した慣性0.79を使う |
| 14%までは回らない | 小さい指令で船が動かなかったことから |
| 前後と旋回の抵抗 | 進む速さ、曲がる速さ、指令を切ったあとの止まり方から |
| 横の抵抗 | 水に浸かる面積からの計算。ログからは「横にはほとんど滑らない」としか言えない |
| GPSの遅れ 0.4秒 | Gazeboで同じ指令を流したときの速さと、実機の速さのずれから |
| LoRa 0.12秒おき、欠け3% | 地上局に届いた時刻から |

推力は、`engineer`が仮定している19.6 Nの6分の1ほどです。重さを9.07 kgと置いた上での値なので、
船をはかりで引っ張る試験をすれば、もっと確かになります。

## 船ごとの個体差

3隻の実物を写すのではなく、同じ図面で別の人が作ったときに出そうな**ばらつきの幅**を決めて、種ごとに引き直します。
種が同じなら同じ3隻になるので、手法どうしは必ず同じ船で比べられます。どんな船が出るかは次で見られます。

```sh
python3 settings.py --config real.yaml --set run.seed=3
```

| 個体差 | 幅(標準偏差) | 決め方 |
|---|---|---|
| 推進器1基ごとの推力 | 12% | 実物の6基では7.7%。6基だけでは狭く見えるので1.5倍にした |
| 抵抗 | 15% | 仮。取り付けの角度や沈み方の違いのぶん |
| 重さ | 5% | 仮。電池と配線の違いで0.45 kg |
| 回り始める指令 | 2% | 仮。ESCの中立点が10マイクロ秒ずれたぶん |
| 向きのセンサーの取り付け | 3度 | 仮 |
| GPSの漂い | 0.3から10 mの間 | 実物は0.14から7.6 m。同じ船でも日によって10倍以上違ったので、船の癖ではなく毎回の運として引く |

どれも標準偏差の2倍より外は出しません。

## 知っておくこと

- BNOのキャリブレーションは、地上で済ませて固定してある前提です。向きの誤差は、取り付けのずれと細かいばらつきだけです。11月の実機は固定していなかったので、記録とシムの差には、そのぶんが入っているかもしれません。
- `run_batch.py`は、PCが遅くてノードが追いつかなかった回を失敗として扱い、次に同じコマンドを打ったときに回し直します。
- 船の中の時計は0.02秒刻みで進みます。そのためEKFは、実機の毎秒30回に対して29回ほど動きます。
- 風と波は入っていません。11/12の停止中の船は200秒で数m動いて見えましたが、風で流されたのかGPSの漂いなのかは、記録からは分けられませんでした。水の流れは`current`で足せます。
- 何をもって成功とするかは、まだどこにも書いていません。`summarize.py`は、各船がどこまで深く降りたかを並べるだけです。
