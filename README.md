# mobile_sim

[JUIZ](https://github.com/OpenJUIZ/juiz) を使った平面移動ロボットのシミュレータです。白黒画像のマップの上でロボットを動かし、LiDAR をシミュレートし、ブラウザで様子を見られます。`.juizapp` として配布し、`juiz run` だけで動かせるようにします。

> 状態: 開発中です。シミュレーション本体、juiz のコンポーネント、ブラウザ画面、.juizapp のビルド、Docker イメージまでできています(最初のリリースはまだ)。計画は [docs/plan.md](docs/plan.md)、進み具合は [Issues](https://github.com/OpenJUIZ/mobile_sim/issues) を見てください。

## できること(予定)

- JUIZ から速度(`juiz_std.geometry.Twist2D`)を受けてロボットを動かす。全方向移動と対向 2 輪を切り替えられる
- 白黒画像のマップと、原点・解像度を書いた mapconf(ROS の map_server と同じ YAML)を読み込む
- マップとの衝突判定
- マップ上での LiDAR のシミュレーション(`juiz_std.sensor.LaserScan`)
- ブラウザの画面で、マップ・ロボット・スキャンを表示し、キーボードで操作する
- Docker で実行する
- 後で GPS と IMU を追加する

[OpenJUIZ/juiz](https://github.com/OpenJUIZ/juiz) の `examples/python/turtle_sim_py` を Rust に移植したものです。

## 使い方

[Releases](https://github.com/OpenJUIZ/mobile_sim/releases) から `.juizapp` を取ってきて、juiz で動かします。

```sh
# juiz を入れる。版はパッケージの juizapp.yaml の juiz(0.2.4 以降。Releases の説明にも書きます)に合わせる
pip install juiz-cli==0.12.0

juiz run mobile_sim-<版>.juizapp
# ブラウザで http://localhost:8000/ を開く
```

- Linux(x86_64・arm64)、macOS(Intel・Apple Silicon)、Windows(x86_64)のプラグインが入っています。
- プラグインは juiz の C ABI で作っているので、pip の `juiz-cli` でも `cargo install juiz_app` で入れた juiz でも動きます(juiz をビルドした rustc の版は問いません)。v0.2.0 までのパッケージは juiz 0.1.0 が要ります。
- 基礎パッケージ(`kind: base`)なので、別の juiz アプリから `depends: { mobile_sim: "^0.3" }` でつなげます(IPC の名前は `mobile_sim`)。
- juiz 0.3.7 からは、起動すると `mobile_sim` という名前でこの機械に登録され、`juiz name list` に出ます。ポートが使われていて 8000 以外で起動しても、同じ機械のアプリは登録から見つけます。`--advertise` を付けると LAN にも広告し、別の機械の `juiz run` が `--depend` なしで見つけます(HTTP には認証が無いので、信頼できる網だけで。[ネーミングサービス](https://openjuiz.github.io/ja/guides/naming/))。

### Docker

```sh
docker run --rm -p 8000:8000 ghcr.io/openjuiz/mobile_sim
# ブラウザで http://localhost:8000/ を開く
```

- イメージは linux/amd64 と linux/arm64 です。`:latest` はリリースの版、`:edge` は main の最新です。
- 別の地図を使うときは、mapconf と画像を置いたディレクトリを `/maps` に入れ、`MOBILE_SIM_MAP` で mapconf を指します。

  ```sh
  docker run --rm -p 8000:8000 -v ./maps:/maps:ro -e MOBILE_SIM_MAP=/maps/my_map.yaml ghcr.io/openjuiz/mobile_sim
  ```

- `docker compose -f docker/compose.yml up` でも動きます(手元でビルドするときは `--build` を付ける)。
- イメージには juiz も入っているので、juiz を別に入れる必要はありません。

mapconf の例:

```yaml
image: default.png        # mapconf からの相対パス
resolution: 0.05          # [m/px]
origin: [-5.0, -5.0, 0.0] # 画像の左下の画素の世界座標 [m, m, rad]
occupied_thresh: 0.65
free_thresh: 0.196
negate: 0
```

## 座標系(Transformations)

juiz 0.2 の Transformations を使い、ロボットと LiDAR を 1 台ずつ Container にして位置を ContainerPose として持たせています(計画は [docs/transformations-plan.md](docs/transformations-plan.md))。

```text
world (static_anchor)            真の座標系(地図画像の座標と同じ)
  └─ robot0 (mobile_robot)       真の位置。robot0 の update が毎周期書く
       └─ lidar0 (mobile_lidar)  取付位置。conf の transforms: に書く
odom0 (static_anchor)            ロボット 0 のオドメトリの原点
  └─ robot0                      オドメトリ(誤差入り)
```

- 位置は `juiz container pose robot0 --reference world`、木は `juiz anchor tree world`、HTTP では `/api/container/pose?identifier=lidar0&reference=world` で読めます。管理画面にも木が出ます。
- LiDAR の取付位置を変えるときは conf の `robot0 -> lidar0` の Transform を直します(`juiz transform update robot0 lidar0 --translation 0.1,0,0.2` で動かしたままでも変えられます)。
- トピック: `odom`(`Pose2DStamped`、frame `odom0`)、`scan`(`LaserScan`、frame `lidar0`)、`lidar_mount`(`PoseStamped`、robot0 から見た lidar0。別の System の mapper 用)。速度はトピック `cmd_vel` で受けます。
- ロボットを増やすときは `odom1`・`robot1`・`lidar1` と Transform を足し、`mobile_robot` の `odom` を `odom1` に、`mobile_lidar` の `base` を `robot1` にします。`sim0` は `robots: []` にして、ロボットより前に書きます。
- `sim0` の `index` つきの Process(`mobile_sim_get_pose` など)と conf の `robots:` は 0.3 系では残しています(0.4 で消す予定)。
- 別の System から `odom0` などへ Transform を張れます(juiz 0.2.1 の System をまたぐ Transform)。mapper_gmapping 0.3 は SLAM の推定を `map → slam_odom0 → odom0` として張るので、mobile_sim の中で `juiz container pose lidar0 --reference map` が読め、画面にも `map` の原点と SLAM が推定したロボットの位置(点線、Anchor ごとに色が違う)が出ます。
- 位置・地図を読むだけの Process(`mobile_sim_get_pose`・`get_odometry`・`get_odom_pose`・`get_map`・`get_map_info`、`mobile_lidar_mount`)は readonly です(juiz 0.2.2 から)。管理画面と `juiz container-process list --long` に印が出ます。

## 構成(予定)

| パス | 中身 |
| --- | --- |
| `crates/mobile_sim_core/` | 車両モデル、マップ、衝突判定、LiDAR(JUIZ に依存しない) |
| `crates/mobile_sim/` | JUIZ のコンポーネント(cdylib) |
| `app/` | `juiz pack` の入力(`juizapp.yaml`、`app.conf`、マップ、ブラウザ画面) |
| `docker/` | Dockerfile と compose.yml |
| `examples/` | 速度を送るサンプル |

## 開発

```sh
cargo build --workspace   # target/debug/libmobile_sim.so などができる
cargo test --workspace
```

Rust 1.89 以降が要ります。juiz_sdk は `=0.12.0` に固定しています(パッケージの中のプラグインは同じ juiz_sdk でそろえるため)。

### juiz で動かす

`juiz` 0.12.0 を入れます(`pip install juiz-cli==0.12.0` か `cargo install juiz_app --version 0.12.0 --locked`)。

```sh
scripts/dev_plugin.sh            # プラグインをビルドして app/plugins/<target>/ に置く
cd app && juiz -f app.conf -d    # http://localhost:8000/ で HTTP ブローカーが立つ
python3 scripts/integration_test.py   # 別の端末で。juiz を起動して HTTP から各プロセスを呼ぶ
```

### パッケージを作る

CI の Release ワークフローが、ターゲットごとにプラグインをビルドして `.juizapp` にまとめ、`juiz run` で結合テストをします。タグ `v<版>`(`app/juizapp.yaml` の `version` と同じ)を push するか、GitHub の画面でそのタグの Release を作ると、Releases に `.juizapp` が載ります。手元では次のとおりです。

```sh
cargo build -p mobile_sim --release
mkdir -p /tmp/plugins/x86_64-unknown-linux-gnu && cp target/release/libmobile_sim.so /tmp/plugins/x86_64-unknown-linux-gnu/
scripts/pack.sh /tmp/plugins dist            # dist/mobile_sim-<版>.juizapp
python3 scripts/integration_test.py --juizapp dist/mobile_sim-<版>.juizapp
```

juiz の新しい版に合わせるときは、`Cargo.toml` の `juiz_sdk`・`juiz_std_types` と `app/juizapp.yaml` の `juiz`(`>=<版>`)を上げます。

### ブラウザ画面

juiz を起動して http://localhost:8000/ を開きます。画面は `app/web/` にあり、HTTP ブローカーの `static_filepaths` で配信します。

- WASD か矢印キー、または右のパッドをドラッグして動かす(離すと止まる)
- マップをクリックするとそこへロボットを置き、ドラッグで向きを決める
- スキャンの線と軌跡は切り替えられる
- juiz の `transformations/tree` から座標系を読み、`world`・`lidar0` などの軸と名前、オドメトリの Anchor(`odom0`)の原点と、オドメトリが思っているロボットの位置(紫の点線)を描く。スキャンは `lidar0` の位置から描く。世界の Anchor は既定で `world`(`?world=<名前>` で変えられる)
- ロボットをクリックで置き直してもオドメトリは変わらないので、そのぶん `odom0` の原点がずれて見える

画面のテストは `node scripts/ui_test.js`(Playwright が要ります。juiz を起動してから)。

コンテナ `mobile_sim`(インスタンス名 `sim0`)の ContainerProcess:

| ContainerProcess | 引数 | 戻り値 |
| --- | --- | --- |
| `mobile_sim_step` | なし | なし(main_loop_ec が 20 Hz で呼ぶ) |
| `mobile_sim_set_velocity` | `velocity: Twist2D`, `index` | なし。トピック `cmd_vel` を購読 |
| `mobile_sim_get_pose` | `index` | `Pose2DStamped`(真の姿勢、frame `map`) |
| `mobile_sim_get_odometry` | `index` | `{time, frame_id, pose, twist, distance}`(`pose` はオドメトリの姿勢) |
| `mobile_sim_get_odom_pose` | `index` | `Pose2DStamped`(オドメトリの姿勢、frame `odom`)。step のたびにトピック `odom` に出す |
| `mobile_sim_get_scan` | `index` | `LaserScan`(何にも当たらないビームは `range_max + 1`)。step のたびにトピック `scan` に出す |
| `mobile_sim_get_map` | なし | 画像(PNG) |
| `mobile_sim_get_map_info` | なし | mapconf の内容と画像の大きさ |
| `mobile_sim_load_map` | `map`(mapconf のパス) | なし |
| `mobile_sim_reset_pose` | `pose: Pose2D`, `index` | なし |
| `mobile_sim_get_state` | なし | 全ロボットの姿勢・速度・スキャン(画面用) |

main_loop_ec は 1 周で `step0` → `get_odom_pose0` → `get_scan0` の順に呼ぶので、トピック `odom` と `scan` は同じ時刻の値が 20 Hz で出ます([mapper_gmapping](https://github.com/OpenJUIZ/mapper_gmapping) はこれを購読して地図を作ります)。

オドメトリは真の動きに誤差を足して積算します。初期姿勢から始まり、`reset_pose` では変わりません(瞬間移動は車輪で測れないため)。誤差はロボットの `odometry` で決めます。

```yaml
"odometry":
  "linear_scale": 1.0     # 並進の倍率(系統誤差)
  "angular_scale": 1.0    # 回転の倍率(系統誤差)
  "linear_noise": 0.02    # 1 m 走ったときの並進の誤差の標準偏差 [m]
  "angular_noise": 0.03   # 1 rad 回ったときの向きの誤差の標準偏差 [rad]
  "drift_noise": 0.02     # 1 m 走ったときの向きの誤差の標準偏差 [rad]
```

書かなければ誤差無しで、オドメトリは真の姿勢と同じになります。誤差の分散は動いた量に比例させているので、step の刻みを変えても誤差の大きさは変わりません。

ロボットの形・速度の上限・LiDAR などは `app/app.conf` のコンテナの引数で変えられます(書き方は `crates/mobile_sim/src/config.rs`)。マップのパスは環境変数 `MOBILE_SIM_MAP` でも上書きできます。

## ライセンス

MIT または Apache-2.0 のどちらか(デュアルライセンス)です。[LICENSE-MIT](LICENSE-MIT)・[LICENSE-APACHE](LICENSE-APACHE) を見てください。
