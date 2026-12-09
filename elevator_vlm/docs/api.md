# 実行系の HTTP API

実行系（ROS 2 のノード `elevator_task`）は、Web UI と一緒に HTTP の API を出しています。画面のボタンはすべてこの API を呼んでいて、[jetson/robot/drive.sh](../../jetson/robot/drive.sh) と自動の通し試験（`elevator_sim/e2e_runner.py`）もこれを使います。

ROS のトピック（`/vlm_drive/command`）で送れるのは `start`、`finish`、`stop`、`ping` だけです（[follow_path.md](follow_path.md) の 5 節）。計画を作る、読み込む、承認するのは、この API でしかできません。

中身は [webui.py](../ros2_ws/src/elevator_task/elevator_task/core/webui.py)（受け口）と [runtime.py](../ros2_ws/src/elevator_task/elevator_task/core/runtime.py)（処理）です。

## 1. つなぎ方

| 項目 | 値 |
| --- | --- |
| URL | `http://<実行系の PC>:8080/`（シミュレーションでは http://localhost:8080/、実機では Orin の 8080） |
| ポート | 設定の `web.port`（既定 8080）。ノードのパラメータ `web_port` を 0 より大きくすると、そちらを使う |
| 待ち受け | 設定の `web.host`（既定 `0.0.0.0`。ほかの PC からもつながる） |
| 認証 | なし |

- 認証がないので、同じネットワークにいる人なら誰でもロボットを動かせます。つなぐネットワークに気をつけてください。
- CORS のヘッダは返しません。別のオリジンのページからブラウザで呼ぶ使い方は想定していません（curl やスクリプトから呼びます）。
- Orin のようにプロキシの環境変数が入っている PC では、`curl --noproxy '*'` のように、プロキシを通さずに呼びます（`drive.sh` もそうしています）。

## 2. 共通のきまり

- `POST` の本文は JSON のオブジェクトです。本文が空なら `{}` とみなします。`Content-Type` は見ません。
- `POST` の答えは、すべて次の形です。

```json
{"ok": true, "message": "計画を読み込みました"}
```

- 受け付けられなかったとき（計画がない、実行中、など）も、HTTP のステータスは **200** で、`ok` が `false` になります。成否は `ok` で見てください。`message` に理由が入ります（日本語）。
- API（`/api/...`）で 200 以外を返すのは、次の 2 つだけです（画像は 6 節）。
  - 400: 本文を JSON として読めない、または JSON のオブジェクトでない（`{"ok": false, "message": "リクエストを読めません: ..."}`）
  - 404: 知らないパス（`POST` なら `{"ok": false, "message": "not found"}`、`GET` なら文字列 `not found`）
- 手順の番号（`from`、`to`）は **1 から数えます**。省く、`0`、空の文字列は、`from` なら最初の手順、`to` なら最後の手順の意味です。
- 計画の作成（`/api/plan`）と実行（`/api/execute`、`start`）は、終わるのを待たずに返ります。`ok: true` は「始めた」の意味です。結果は `GET /api/state` で見ます。

## 3. 一覧

| メソッドとパス | 本文 | すること |
| --- | --- | --- |
| `GET /` | | 画面（HTML） |
| `GET /api/state?since=<id>` | | 状態と記録（JSON） |
| `GET /snapshot.jpg` | | カメラ画像 1 枚 |
| `GET /stream.mjpg` | | カメラ映像 |
| `GET /extra/<名前>.jpg` | | 追加のカメラの画像 1 枚 |
| `POST /api/plan` | `{"instructions": "1行に1指示"}` | 指示文から計画を作る（VLM が作る） |
| `POST /api/set_plan` | `{"plan": {...}}` | 計画の JSON を直接読み込む |
| `POST /api/load_preset` | `{"name": "path_10m.json"}` | 用意済みの計画を読み込む |
| `POST /api/execute` | `{"from": 1, "to": 3}`（省略可） | 計画を承認して、すぐに実行する |
| `POST /api/arm` | `{"from": 1, "to": 3}`（省略可） | 計画を承認して、開始の合図（`start`）を待つ |
| `POST /api/disarm` | | 承認を取り消す |
| `POST /api/command` | `{"command": "start"}` | 外からの合図（`start` / `finish` / `stop` / `ping`）。ROS のトピックと同じもの |
| `POST /api/finish` | | ここまで: その場で止めて、成功として終える |
| `POST /api/stop` | | 停止 |
| `POST /api/reset` | | 停止を解除する |
| `POST /api/trigger` | `{"name": "call"}` | 設定で足したボタンを押す（ROS のサービスを呼ぶ） |

## 4. 計画を作る・読み込む

### POST /api/plan

指示文から計画を作ります。画面の「計画を作る」と同じです。

```json
{"instructions": "扉が開いたら中に入って\n中に入ったら180度旋回して"}
```

- `instructions` は 1 行に 1 つの指示です（改行で区切る。空の行は無視）。
- 今のカメラの画像を 1 枚添えて、VLM に頼みます（画像がまだなければ、文字だけで頼む）。VLM の答えが検査（7 節）に通らなければ、理由を添えて 1 回だけ作り直させます。
- すぐに `{"ok": true, "message": "計画を作成しています"}` が返ります。作り終わったかは、`GET /api/state` の `plan_state` で見ます。`planning`（作成中）から、`ready`（できた）か `error`（失敗。理由は `plan_error`）になります。
- 作り始めた時点で、今の計画と承認は消えます。

断られるとき: 指示文が空（`指示文が空です`）、実行中（`実行中は計画を作り直せません`）、作成中（`計画を作成中です`）。

### POST /api/set_plan

計画の JSON（7 節）を直接読み込みます。VLM は使いません。

```json
{"plan": {"steps": [{"instruction": "左に90度回って", "when": {"type": "now"}, "do": {"skill": "rotate", "angle_deg": 90}, "timeout_s": 30}]}}
```

- `plan` は、JSON を文字列にしたものでもかまいません。
- 検査に通らなければ `ok: false` で、どの手順のどこが悪いかが `message` に入ります（例: `手順1 do: angle_deg は 0 以外で ±360 度以内です（999）`）。
- 読み込むと、承認は取り消されます。

断られるとき: 検査に通らない、実行中（`実行中は計画を差し替えられません`）。

### POST /api/load_preset

用意済みの計画を読み込みます。

```json
{"name": "path_10m.json"}
```

- 使える名前は、`GET /api/state` の `presets` にあります。設定の `plan_dir` にある `.json` のファイルで、`plan_dir` が空ならパッケージの [plans/](../ros2_ws/src/elevator_task/plans) です。
- 読み込んだ後は `set_plan` と同じです（承認は取り消される）。

断られるとき: 一覧にない名前（`用意済みの計画にありません: <名前>`）、ほかは `set_plan` と同じ。

## 5. 実行する・止める

### POST /api/execute

表示中の計画を承認して、すぐに実行します。画面の「承認して実行」と同じです。

```json
{"from": 2, "to": 3}
```

- 範囲を省けば、計画の全部を実行します。
- 設定の `drive.require_arm` に関係なく走ります。
- 答えは `実行を始めました`（範囲を絞ったときは `実行を始めました（手順2〜3）`）です。

断られるとき: 実行中（`すでに実行中です`）、計画がない・作成中・作成に失敗した（`承認できる計画がありません`）、停止中（`停止中です. 先に「停止を解除」を押してください`）、範囲が正しくない（`範囲が正しくありません（2〜1、手順は 1〜3）` など）。

### POST /api/arm

計画を承認して、開始の合図（`start`）を待ちます。画面の「承認して開始の合図を待つ」と同じです。ここではまだ走りません。

```json
{"from": 1, "to": 1}
```

- 範囲を省けば、計画の全部を承認します。承認した範囲は、`GET /api/state` の `drive.armed` に出ます。
- 承認は、走った後も残ります（同じ範囲で何度でも `start` できる）。設定の `drive.disarm_after_start` が true なら、1 回走るごとに取り消されます。
- 計画を作り直す・読み込む、`stop`、`disarm` で取り消されます。

断られるとき: `execute` と同じです（実行中のときだけ、`実行中です`）。

### POST /api/disarm

承認を取り消します。待っていないときも `ok: true` です（`開始の合図は待っていません`）。

### POST /api/command

外からの合図です。ROS のトピック `/vlm_drive/command` に出すのと同じもので、記録の `source` が `web` になる点だけが違います（トピックからは `ros`）。

本文は次のどちらかです。

- `{"command": "start", "from": 2, "to": 4}`（`from`、`to` は `start` のときだけ使う。省略可）
- `{"text": "start"}`（トピックに出す文字列と同じもの。`{"command": ...}` の JSON を文字列にしたものも可）

| 合図 | すること |
| --- | --- |
| `start` | 承認して待っている計画を走らせる。範囲を省けば、承認した範囲。設定の `drive.require_arm` が true（既定）なら、承認していない計画では走らない |
| `finish` | `POST /api/finish` と同じ |
| `stop` | `POST /api/stop` と同じ |
| `ping` | 何もしない（届くかの確かめ） |

- 合図の名前は、大文字と小文字を区別しません。
- 最後に受けた合図とその答えは、`GET /api/state` の `last_command`（と `drive.last_command`）に残ります。

断られるとき（`start`）: 実行中（`すでに実行中です`）、承認していない（`開始の合図を受けられる計画がありません（画面で「承認して開始の合図を待つ」を押してください）`）、ほかは `execute` と同じ。知らない合図は `知らない合図です: ...`。

### POST /api/finish

ここまで: 実行中なら、その場で止めて**成功**として終えます。残りの手順は実行しません。結果（`drive.result`）は `finished` になります。

断られるとき: 実行していない（`実行していません`）。

### POST /api/stop

停止します。画面の「停止」と同じです。

- 実行を中断して速度を 0 にし、安全ゲートにも停止を頼みます（ROS のサービス `safety/stop`）。
- 承認も取り消します。
- 解除（`/api/reset`）するまで、`execute` も `arm` も通りません。
- 安全ゲートに伝えられなかったときは `ok: false`（`安全ゲートに停止を伝えられません: ...`）が返りますが、実行系の側は止まっています。
- ロボット全体を止めるのは、台車の非常停止です。この停止は VLM の側を止めるだけです。

### POST /api/reset

停止を解除します。安全ゲートの停止も解除します（ROS のサービス `safety/reset`）。実行は再開しません。走らせるときは、承認からやり直します。

断られるとき: 実行の中断が終わっていない（`実行の中断が終わるまで待ってください`）、安全ゲートが解除に応じない（`安全ゲートの停止を解除できません: ...`）。

### POST /api/trigger

設定の `web.buttons` で足したボタンを押します。ボタンの `service`（std_srvs/Trigger）を呼び、その答え（`success`、`message`）を `ok`、`message` として返します。

```json
{"name": "call"}
```

- 使える名前は、`GET /api/state` の `buttons` にあります。
- サービスが見つからない、3 秒たっても答えがない、などのときは `ok: false` です。

断られるとき: 知らない名前（`知らないボタンです: <名前>`）。

## 6. 状態と映像を見る

### GET /api/state?since=<id>

全体の状態を JSON で返します。画面は 0.5 秒ごとにこれを読んでいます。

| 項目 | 中身 |
| --- | --- |
| `time` | 実行系の時計（ROS の時刻）[秒] |
| `task_state` | 実行の状態。`idle`（待機）、`running`（実行中）、`done`（完了）、`failed`（失敗）、`stopped`（停止で中断） |
| `task_message` | 実行の結果の説明 |
| `stopped` | 停止中か（`/api/reset` で解除するまで true） |
| `plan_state` | 計画の状態。`none`（なし）、`planning`（作成中）、`ready`（できた）、`error`（失敗） |
| `plan_error` | 計画を作れなかった理由 |
| `plan` | 今の計画（7 節の形）。なければ `null` |
| `plan_latency_s` | VLM が計画を作るのにかかった時間 [秒] |
| `executor` | 手順ごとの進み具合（下） |
| `drive` | 途中から・ここまでの状態。ROS のトピック `/vlm_drive/state` と同じもの（下） |
| `last_command` | 最後に受けた合図（`/api/command` か ROS のトピック）とその答え（`command`、`ok`、`message`、`source`、`time`、`wall`） |
| `path` | 道に沿って走る（follow_path）の進み具合（走った距離 `traveled_m`、上限 `limit_m`、答えの数など）。走り終えた後も、次の実行まで最後の値が残る。まだ走っていなければ `null` |
| `follow_path_cfg` | 道に沿って走る設定（`step_m`、`speed`、`default_distance_m`、`max_distance_m`） |
| `pose` | ロボットの位置と向き `[x, y, yaw]`（オドメトリの座標。m、m、rad）。なければ `null` |
| `robot_status` | 入力の異常の一覧（`カメラ画像が未受信`、`オドメトリが古い（1.2 秒前）` など）。空なら異常なし |
| `vlm` | VLM サーバ（`base_url`、`model`）と、つながるか（`ok`、`info`）。5 秒ごとに確かめる（実行中は確かめない） |
| `last_check` | 最後の yes / no の判定（`answer`、`latency_s`、`stamp`、`error`）。まだなければ `null` |
| `buttons` | `/api/trigger` で押せるボタン（`name`、`label`） |
| `extra_cameras` | `/extra/<名前>.jpg` で見られるカメラ（`name`、`label`） |
| `instructions` | 設定の既定の指示文（画面の入力欄の初期値） |
| `presets` | `/api/load_preset` で読み込める計画の名前 |
| `status` | 設定の `web.status_topics` で受けている状態（`name`、`label`、`data`） |
| `run_dir` | 記録を保存している場所（保存しないなら空） |
| `events` | 記録（下） |

`drive` の中身です（例は [follow_path.md](follow_path.md) の 5 節）。

| 項目 | 中身 |
| --- | --- |
| `active` | VLM の指示で走らせているか |
| `armed` | 承認して開始の合図を待っている範囲 `[最初, 最後]`（1 から数える）。待っていなければ `null` |
| `range` | 今か直前に実行した範囲（1 から数える）。まだなら `null` |
| `step` | 実行中の手順の番号（1 から数える。実行していなければ 0） |
| `skill` | 実行中の手順のスキル（実行していなければ空） |
| `phase` | 実行中の手順の段階（`executor` の `phase` と同じ。実行中のときだけ） |
| `traveled_m`、`limit_m` | 道に沿って走った距離と上限（道に沿って走っているときだけ） |
| `run` | 実行を始めた回数 |
| `result` | 直前の実行の結果。`done`（完了）、`finished`（ここまでで終了）、`failed`（失敗）、`stopped`（停止）。まだなら空 |
| `source` | 直前の実行を始めたもの（`web`、`ros`）。まだなら空 |
| `steps` | 計画の手順の数 |
| `plan_ready` | 計画ができているか |
| `task_state`、`message`、`stopped`、`last_command` | 上の `task_state`、`task_message`、`stopped`、`last_command` と同じ |

`executor` の中身です。**ここの番号だけ 0 から数えます**（`drive` と、API の `from`、`to` は 1 から）。

| 項目 | 中身 |
| --- | --- |
| `current` | 実行中か、直前に実行した手順の番号（0 から数える。まだなら -1） |
| `range` | 実行する範囲 `[最初, 最後]`（0 から数える）。まだなら `null` |
| `steps` | 手順ごとの状態の配列。`phase` は `pending`（まだ）、`waiting`（条件待ち）、`acting`（動作中）、`done`（完了）、`failed`（中止）、`skipped`（範囲の外か、ここまでの後）、`finished`（ここまでで打ち切った）。ほかに `message`、判定の回数 `checks`、連続した答え `streak_answer` と `streak` など |

`events`（記録）です。

- 1 件ずつ `{"id": 番号, "wall": UNIX 時刻, "kind": 種類, ...}` の形です（`kind` は `plan_ready`、`step_start`、`check`、`run_end` など）。同じものが `run_dir` の `events.jsonl` にも保存されます。
- `since` に番号を渡すと、それより後の記録だけを返します（省けば 0）。1 回に返すのは最新の 200 件まで、手元に持っているのは最新の 400 件までです。
- 続けて読むときは、受け取った最後の `id` を、次の `since` に渡します。

### 画像

| パス | 中身 |
| --- | --- |
| `GET /snapshot.jpg` | カメラ画像 1 枚（JPEG）。指差した点、目標点、状態を重ねたもの |
| `GET /stream.mjpg` | 同じものの映像（MJPEG。`multipart/x-mixed-replace`）。毎秒 `web.stream_hz` 枚（既定 5） |
| `GET /extra/<名前>.jpg` | 追加のカメラ（`web.extra_cameras`）の画像 1 枚（JPEG） |

画像がまだ届いていなければ、503（文字列 `no image yet`）を返します。

## 7. 計画の JSON

`/api/set_plan` に渡すもの、`/api/state` の `plan`、[plans/](../ros2_ws/src/elevator_task/plans) のファイルは、どれもこの形です。

```json
{"steps": [
  {"instruction": "扉が開いたら中に入って",
   "when": {"type": "when_true", "condition": "The way directly in front of the robot is open: no door panel blocks any part of it."},
   "do": {"skill": "go_to_visual_target", "target": "center of the elevator car floor"},
   "timeout_s": 120},
  {"instruction": "中に入ったら180度旋回して",
   "when": {"type": "now"},
   "do": {"skill": "rotate", "angle_deg": 180},
   "timeout_s": 30}
]}
```

1 つの手順は、`instruction`（元の指示文。表示と記録に使う）、`when`（いつ）、`do`（何を）、`timeout_s`（時間切れ）でできています。

| `when.type` | 意味 |
| --- | --- |
| `now` | すぐに始める |
| `when_true` | `condition` が成り立ったら始める。VLM が画像を見て yes / no で判定し、同じ答えが続いたら確定する（設定の `executor.confirm_count`、既定 2 回） |
| `after_false_then_true` | `condition` が一度成り立たないのを確かめた後、成り立ったら始める（「再び扉が開いたら」） |

| `do.skill` | 項目 | 範囲（既定） |
| --- | --- | --- |
| `rotate` | `angle_deg`: その場で回る角度。正が左回り | 0 以外、±360 度以内 |
| `move_straight` | `distance_m`: まっすぐ進む距離。負なら後ろへ | 0 以外、±3 m 以内 |
| `go_to_visual_target` | `target`: 画像の中の行き先（VLM が指差す） | 空でない文字列 |
| `wait` | `seconds`: 待つ時間 | 0 より大きく、600 秒以内 |
| `follow_path` | `path`: 沿って走るもの、`distance_m`: 走る距離（0 は決めない）、`stop_when`: 止まる条件（使わないなら空の文字列） | `path` は空でない文字列、`distance_m` は 0〜100 m |

- `timeout_s` は、条件待ちと動作を合わせた、手順全体の時間切れです（0 より大きく、1800 秒以内）。
- 手順の数は 1〜12 です。
- 範囲は、設定の `limits`（`max_angle_deg`、`max_distance_m`、`max_wait_s`、`max_path_distance_m`、`max_timeout_s`、`max_steps`）で変えられます。
- `condition`、`target`、`path`、`stop_when` は、VLM への問いかけにそのまま使うので、英語で書きます（用意済みの計画もそうしています）。
- 道に沿って走る（follow_path）の詳しい動きは、[follow_path.md](follow_path.md) にあります。

## 8. 使い方の例

実機の Orin の上で、curl で呼ぶ例です。ほかの PC から呼ぶときは、`127.0.0.1` を Orin のアドレスにします。同じ操作は [jetson/robot/drive.sh](../../jetson/robot/drive.sh) にもまとめてあります（`bash jetson/robot/drive.sh load path_10m.json` など）。

### 用意済みの計画を承認して、ROS1システムからの start を待つ

```bash
curl -s --noproxy '*' -X POST http://127.0.0.1:8080/api/load_preset -d '{"name": "path_10m.json"}'
```

```bash
curl -s --noproxy '*' -X POST http://127.0.0.1:8080/api/arm -d '{}'
```

この後、ROS1システムが `/vlm_drive/command` に `start` を出すと走り出します。HTTP から出すときは、次のとおりです。

```bash
curl -s --noproxy '*' -X POST http://127.0.0.1:8080/api/command -d '{"command": "start"}'
```

### 指示文から計画を作って実行し、途中で終える

```bash
curl -s --noproxy '*' -X POST http://127.0.0.1:8080/api/plan -d '{"instructions": "道に沿って走って"}'
```

`plan_state` が `ready` になるまで待ちます（`error` なら、`plan_error` に理由が出ます）。

```bash
curl -s --noproxy '*' http://127.0.0.1:8080/api/state | python3 -c 'import json, sys; s = json.load(sys.stdin); print(s["plan_state"], s["plan_error"])'
```

計画を確かめてから実行します。

```bash
curl -s --noproxy '*' http://127.0.0.1:8080/api/state | python3 -c 'import json, sys; print(json.dumps(json.load(sys.stdin)["plan"], ensure_ascii=False, indent=2))'
```

```bash
curl -s --noproxy '*' -X POST http://127.0.0.1:8080/api/execute -d '{}'
```

途中で終えるときは、次のとおりです。

```bash
curl -s --noproxy '*' -X POST http://127.0.0.1:8080/api/finish
```
