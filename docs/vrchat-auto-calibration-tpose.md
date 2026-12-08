# VRChat FBT キャリブレーション連動・自動理想 T ポーズ化ガイド

VRChat 内の **「Calibrate FBT」** 操作をリアルタイムに検知し、仮想トラッカー出力を自動で理想 T ポーズ（HMD 基準の直立姿勢／保存テンプレート）へ切り替え、確定後に滑らかに通常トラッキングへ復帰させる仕組みの設計・実装リファレンスです。

本ドキュメントは `poyasimu-track` で実運用・検証済みのフローを、**他の FBT / 仮想トラッカー / OSC ツールへそのまま移植・再利用できる形**でまとめています。

---

## 1. 背景と全体像

### 解決したい課題

寝姿勢推定・座位推定・カスタム IK などの仮想トラッカーは、通常時に直立以外の姿勢を出力します。この状態で VRChat の **Calibrate FBT** を開くと、アバターのボーンとトラッカーが一致せずキャリブレーションに失敗します。かといって毎回デスクトップ UI や端末から手動で「較正モード」へ切り替えるのは手間がかかります。

### 基本アプローチ

1. **開始検知**：VRChat が出力する `output_log_*.txt` をリアルタイム監視（tail）し、ユーザーが VRChat で「Calibrate FBT」を開いた瞬間を検知する。
2. **自動 T ポーズ保持**：検知した瞬間に送信直前のトラッカー出力を **HMD 位置・水平向き基準の理想 T ポーズ** へ切り替える（元の推定状態やキャリブレーション設定は壊さない）。
3. **完了検知**：VRChat でユーザーがキャリブレーションを確定した際のログ（**孤立した `isRemeasure:True`**）をデバウンス付きで検知し、T ポーズ保持を終了する。
4. **滑らかな復帰**：T ポーズ最終フレームから通常トラッキング出力へ **0.65 秒の Smoothstep + NLerp 補間** で戻し、アバターの急激な跳ねを防ぐ。

```mermaid
sequenceDiagram
    participant User as ユーザー (VRChat)
    participant Log as VRChat output_log_*.txt
    participant Watch as LogWatcher (100ms poll)
    participant App as トラッカー制御ループ (60Hz)
    participant Out as SteamVR Driver / VRChat OSC

    App->>Out: 通常トラッキング姿勢を送信
    User->>Log: 「Calibrate FBT」を押下
    Note over Log: アバターリロード開始<br/>Initialize Limb → isRemeasure:True → CacheComponents → Initialize SixPoint
    Watch->>Log: 追記分を読み込み
    Note over Watch: 途中の isRemeasure:True は<br/>後続行でキャンセル
    Watch-->>App: CalibrationPreparing 発火
    App->>App: autoCalHold = true (タイムアウト設定)
    loop キャリブレーション画面中
        App->>App: HMD 基準の理想 T ポーズを生成
        App->>Out: 理想 T ポーズをそのまま送信（補間なし）
    end
    User->>Log: 両トリガーで FBT 確定
    Note over Log: 単独で Measure Human Avatar ... isRemeasure:True 出力
    Watch->>Log: isRemeasure:True を検知 (pendingRemeasure = true)
    Note over Watch: 150ms キャンセル行が来なければ確定
    Watch-->>App: CalibrationCompleted 発火
    App->>App: autoCalHold = false / Recovery 開始
    loop 0.65 秒間
        App->>Out: T ポーズ最終フレーム → 通常姿勢へ Smoothstep 補間送信
    end
    App->>Out: 通常トラッキング姿勢を送信
```

---

## 2. VRChat ログファイルの検出と安全な Tail

### ファイル名と保存場所

VRChat は起動ごとに以下の命名規則でログファイルを生成します。

- ファイル名：`output_log_YYYY-MM-DD_HH-MM-SS.txt`（判定：`output_log_` で始まり `.txt` で終わる）

保存ディレクトリは環境ごとに以下を探索します（設定や環境変数での明示上書きを最優先にします）。

| 環境 | 標準パス |
| --- | --- |
| Windows（ネイティブ） | `%LOCALAPPDATA%Low\VRChat\VRChat`（`%USERPROFILE%\AppData\LocalLow\VRChat\VRChat`） |
| Linux（Steam / Proton） | `<SteamLibrary>/steamapps/compatdata/438100/pfx/drive_c/users/steamuser/AppData/LocalLow/VRChat/VRChat` |

Linux の Steam 環境では、既定の Steam ルート候補に加えて `steamapps/libraryfolders.vdf` 内の `"path"` エントリをすべて読み取り、別ドライブにインストールされた Steam ライブラリも自動探索するのが確実です。

- Steam ルート候補：
  - `~/.local/share/Steam`
  - `~/.steam/steam`
  - `~/.var/app/com.valvesoftware.Steam/.local/share/Steam`（Flatpak）

### Tail 実装の 4 つのポイント

| ポイント | 理由・実装方針 |
| --- | --- |
| **初回アタッチ時は末尾（EOF）へシーク** | 起動前の古いログ行に含まれる過去のキャリブレーション記録で誤発火するのを防ぐ |
| **新しいファイルへ切替時は先頭（offset 0）から読む** | VRChat 再起動直後に生成された新ファイルの冒頭イベントを取りこぼさないため。ディレクトリ再スキャンは 2 秒間隔で十分 |
| **ファイル縮小（truncate）対策** | `file_size < offset` を検知したら `offset = 0` にリセットし、不完全行・pending 状態をクリア |
| **チャンク読み込み＋不完全行バッファ** | 書き込み途中の行を途中で判定しないよう `'\n'` 単位で確定させ、末尾の `'\r'` を除去。1 回最大 256 KB 程度に制限し、不完全行バッファも 16 KB 上限で保護 |

最新ファイル選択は **最終更新時刻（`mtime`）が最も新しいもの** を選び、同時刻ならファイル名の辞書順が大きい方を採用します。ポーリング間隔は **100 ms（10 Hz）** で遅延と負荷のバランスが良好です。

---

## 3. VRChat ログ例とイベント判定ロジック

### 実際の VRChat ログ例

#### パターン A：現行 VRChat（SixPoint アバターリロード方式）

**1) ユーザーが VRChat 内で「Calibrate FBT」を押した直後のログバースト**

```text
2026.12.06 16:12:47 Debug      -  [Behaviour] Switching user to avatar SampleAvatar
2026.12.06 16:12:47 Debug      -  [Behaviour] Initialize Limb Avatar VRCPlayer[Local] 1 True 1
2026.12.06 16:12:47 Debug      -  Measure Human Avatar Avatar isRemeasure:True
2026.12.06 16:12:48 Debug      -  [Behaviour] CacheComponents: ParticleSystems 1, AudioSources 3
2026.12.06 16:12:48 Debug      -  [Behaviour] Initialize SixPoint Avatar VRCPlayer[Local] 1 True 8
```

**2) ユーザーがキャリブレーションを確定した直後のログ（単独出力）**

```text
2026.12.06 16:12:59 Debug      -  Measure Human Avatar Avatar isRemeasure:True
```

#### パターン B：従来／別バージョンのログ形式（後方互換）

```text
2026.12.05 19:05:00 Log - [FBT] Preparing for calibration...
2026.12.05 19:05:03 Log - [FBT] Calibrating trackers...
2026.12.05 20:00:01 Log - Calibrate FBT and reload avatar...
```

### 最大のハマりどころ：`isRemeasure:True` の誤検知回避

現行 VRChat では、**「Calibrate FBT」を押したときのアバターリロード途中にも `Measure Human Avatar Avatar isRemeasure:True` が 1 回出力されます**（上記パターン A-1 の 3 行目）。

これを単純な文字列一致で「キャリブレーション完了」とみなすと、キャリブレーション画面に入った瞬間に T ポーズが解除されてしまいます。

**解決策（150 ms 孤立デバウンス）**：

- アバターリロード中の `isRemeasure:True` は、直前・直後に `Initialize Limb Avatar VRCPlayer[Local]`、`CacheComponents:`、`Initialize SixPoint Avatar VRCPlayer[Local]` が連続して出力されます。
- 一方、キャリブレーション確定時の `isRemeasure:True` は **単独（孤立）** で出力されます。
- したがって、`isRemeasure:True` を読んだ時点では **保留（`pendingRemeasure = true`）** にとどめ、**150 ms 以内にリロード関連行が来なければ `CalibrationCompleted` を確定発火** します。

### マッチルール一覧

| イベント種別 | マッチ部分文字列 | 挙動 |
| --- | --- | --- |
| `CalibrationPreparing` | `Calibrate FBT and reload avatar`<br>`Preparing for calibration`<br>`Initialize SixPoint Avatar VRCPlayer[Local]` | 保留中の `pendingRemeasure` を破棄し、T ポーズ保持を開始 |
| 完了候補（保留） | `Measure Human Avatar Avatar isRemeasure:True` | `pendingRemeasure = true`、時刻を記録 |
| 完了候補キャンセル | `CacheComponents:`<br>`Initialize Limb Avatar VRCPlayer[Local]` | リロード途中のバーストと判断し `pendingRemeasure = false` に破棄 |
| `CalibrationCompleted` | 保留から **150 ms** 経過（他イベント・キャンセル行なし） | T ポーズ保持を終了し、補間復帰へ移行 |
| `CalibrationSampling` | `Calibrating trackers` | 補助観測イベント（他イベント未発生時に通知） |

### 実装例（C++ / 移植用コア抜粋）

実際の実装は [src/vrchat_log.cpp](../src/vrchat_log.cpp) にあります。コアの行分類とデバウンス処理は以下の通りです。

```cpp
enum class VrchatLogEventKind {
    None,
    CalibrationPreparing,
    CalibrationSampling,
    CalibrationCompleted,
};

VrchatLogEventKind classifyLine(std::string_view line) {
    if (line.find("Calibrate FBT and reload avatar") != std::string_view::npos
        || line.find("Preparing for calibration") != std::string_view::npos
        || line.find("Initialize SixPoint Avatar VRCPlayer[Local]") != std::string_view::npos) {
        return VrchatLogEventKind::CalibrationPreparing;
    }
    if (line.find("Calibrating trackers") != std::string_view::npos) {
        return VrchatLogEventKind::CalibrationSampling;
    }
    return VrchatLogEventKind::None;
}

// 追記された各行に対する処理
void processLine(std::string_view line, SteadyTime now, VrchatLogPollResult& result) {
    auto kind = classifyLine(line);
    if (kind == VrchatLogEventKind::CalibrationPreparing) {
        pendingRemeasure_ = false;
        pendingRemeasureLine_.clear();
        result.event = kind;
        result.matchedLine = std::string(line);
    } else if (line.find("Measure Human Avatar Avatar isRemeasure:True") != std::string_view::npos) {
        // リロード途中のバーストと区別するため 150ms 保留する
        pendingRemeasure_ = true;
        pendingRemeasureLine_ = std::string(line);
        pendingRemeasureAt_ = now;
    } else if (line.find("CacheComponents:") != std::string_view::npos
               || line.find("Initialize Limb Avatar VRCPlayer[Local]") != std::string_view::npos) {
        pendingRemeasure_ = false;
        pendingRemeasureLine_.clear();
    } else if (kind == VrchatLogEventKind::CalibrationSampling) {
        if (result.event == VrchatLogEventKind::None) {
            result.event = kind;
            result.matchedLine = std::string(line);
        }
    }
}

// poll() 末尾のデバウンス確定チェック
if (pendingRemeasure_ && result.event == VrchatLogEventKind::None
    && now - pendingRemeasureAt_ >= std::chrono::milliseconds(150)) {
    pendingRemeasure_ = false;
    result.event = VrchatLogEventKind::CalibrationCompleted;
    result.matchedLine = std::move(pendingRemeasureLine_);
    pendingRemeasureLine_.clear();
}
```

> [!TIP]
> Python や Rust / C# などに移植する場合も、状態変数は「現在のファイルパス・読込オフセット・不完全行バッファ・`pendingRemeasure` フラグ・`pendingRemeasureAt` 時刻」の 5 つだけで完結します。

---

## 4. 理想 T ポーズの生成（HMD 基準・座標系の注意点）

### 設計上の 2 つの重要ルール

1. **トラッカー（腰・膝・足・胸）は「HMD 位置 + 水平 Yaw のみ」を基準に直立させる**
   - VRChat はキャリブレーション時、ユーザーが座っていてもアバターを HMD の高さにピン留めします（足が床の下に突き抜ける形になるのが正常です）。
   - HMD の Pitch（上下見上げ/見下げ）や Roll（首かしげ）をトラッカーに反映してしまうと、確認のために下を向いた瞬間に足元が前後に大きく揺れてキャリブレーションが狂います。
2. **`Head`（特に VRChat OSC `/tracking/trackers/head`）には実 HMD の 3D 回転をそのまま渡す**
   - VRChat OSC Trackers で `/tracking/trackers/head` を送る場合、VRChat は受信した `/head` 姿勢と実際の HMD 姿勢の差分から空間整列を行います。
   - ここに Yaw のみの水平回転を送ってしまうと、ユーザーが上下を向いたときに VRChat 側が空間全体を逆回転させ、全トラッカーが大きく振り回されます。必ず実際の 3D HMD 回転を保持してください。

### 水平前方向 `horizontalForward` の計算

真上・真下を向いたときでも数値的に破綻しないよう、`headRight` から水平前方向を求めるのを優先します（右手系：`+Y` 上、`-Z` 前）。

```cpp
// src/solver.cpp より
Vec horizontalForward(const Input& in) {
    if (std::abs(in.headRight.y) < 0.7) {
        Vec byRight = flat(cross(up, in.headRight));
        if (length(byRight) > 0.2)
            return unit(byRight, { 0, 0, -1 });
    }
    return unit(flat(in.forward), unit(cross(up, in.headRight), { 0, 0, -1 }));
}
```

### 方式 A：身長ベースの組み込み直立姿勢（Builtin）

ユーザーの身長 `height`（メートル）から、目線高さを `0.94 * height` として各トラッカーを配置します（[src/solver.cpp](../src/solver.cpp#L439-L456)）。

| 部位 | 基準床（`floor = head - up * height * 0.94`）からの位置 | 回転 |
| --- | --- | --- |
| `Head` | `in.head` | 実 HMD 3D 回転 `orientation(headUp, headForward)` |
| `Chest` | `floor + up * (height * 0.75)` | `orientation(up, horizontalForward)` |
| `Waist` | `floor + up * (height * 0.53)` | `orientation(up, horizontalForward)` |
| `LeftKnee` / `RightKnee` | `floor ± lateral * (0.105 * scale) + up * (0.46 * scale) + forward * (0.03 * scale)` | `orientation(up, horizontalForward)` |
| `LeftFoot` / `RightFoot` | `floor ± lateral * (0.105 * scale) + up * (0.05 * scale)` | `orientation(up, horizontalForward)` |

※ `scale = height / 1.70`、`lateral = cross(up, horizontalForward)`（左手側が `+`、右手側が `-`）。

```cpp
Skeleton calibrationPose(const Input& in, double height) {
    Skeleton s { };
    const double scale = height / 1.70;
    const Vec forward = horizontalForward(in);
    const Vec lateral = cross(up, forward);
    const Quat q = orientation(up, forward);

    Vec floor = in.head - up * (height * 0.94);
    // OSC /head 整列のため Head は実 HMD の 3D 回転を維持する
    s.nodes[Head]  = { in.head, orientation(cross(in.headRight, in.forward), in.forward) };
    s.nodes[Chest] = { floor + up * (height * 0.75), q };
    s.nodes[Waist] = { floor + up * (height * 0.53), q };
    for (int i = 0; i < 2; ++i) {
        Vec base = floor + lateral * ((i == 0 ? 1 : -1) * 0.105 * scale);
        s.nodes[LeftKnee + i] = { base + up * (0.46 * scale) + forward * (0.03 * scale), q };
        s.nodes[LeftFoot + i] = { base + up * (0.05 * scale), q };
    }
    return s;
}
```

### 方式 B：カスタム保存テンプレート（任意）

特殊体型のアバターなど、身長比例の既定姿勢では合わせにくい場合は、良い姿勢を HMD 水平 Yaw 座標系のローカル姿勢として JSON 保存し、任意の位置・向きで再現できます（[src/trigger_cal.cpp](../src/trigger_cal.cpp#L111-L234)）。

- **保存時（ワールド → HMD Yaw ローカル）**：
  - `invYaw = conjugate(orientation(up, horizontalForward(in)))`
  - `local.p = rotate(invYaw, tracker.p - in.head)`
  - `local.q = normalize(multiply(invYaw, normalize(tracker.q)))`
- **再生時（HMD Yaw ローカル → ワールド）**：
  - `yaw = orientation(up, horizontalForward(in))`
  - `world.p = in.head + rotate(yaw, local.p)`
  - `world.q = normalize(multiply(yaw, normalize(local.q)))`
- **バリデーション**：有限値であること、HMD からの距離 `<= 4.0 m`、クォータニオンノルム二乗が `[0.95, 1.05]` の範囲内であること。

JSON フォーマット例（SlimeVR のキー名 `body:hip`, `body:left_upper_leg`, `body:right_upper_leg`, `body:left_foot`, `body:right_foot` もエイリアスとして受理可能）：

```json
{
  "version": 1,
  "saved_at_ms": 1765000000000,
  "trackers": {
    "waist":      { "position": { "x":  0.00, "y": -0.697, "z":  0.00 }, "rotation": { "w": 1, "x": 0, "y": 0, "z": 0 } },
    "left_knee":  { "position": { "x": -0.105, "y": -1.138, "z": -0.03 }, "rotation": { "w": 1, "x": 0, "y": 0, "z": 0 } },
    "right_knee": { "position": { "x":  0.105, "y": -1.138, "z": -0.03 }, "rotation": { "w": 1, "x": 0, "y": 0, "z": 0 } },
    "left_foot":  { "position": { "x": -0.105, "y": -1.548, "z":  0.00 }, "rotation": { "w": 1, "x": 0, "y": 0, "z": 0 } },
    "right_foot": { "position": { "x":  0.105, "y": -1.548, "z":  0.00 }, "rotation": { "w": 1, "x": 0, "y": 0, "z": 0 } }
  }
}
```

---

## 5. メインループ統合・安全ガード・補間復帰

### 自動保持のライフサイクルと安全ガード

[src/app.cpp](../src/app.cpp#L597-L781) における自動 T ポーズ保持の制御フローです。

1. **開始（`CalibrationPreparing` 受信時）**
   - 通常トラッキング中であれば `autoCalHold = true` にし、タイムアウト期限 `autoCalHoldUntil = now + max(15s, calArmTimeoutS)`（既定 60 秒）を設定。
2. **安全ガード（毎フレーム評価）**
   - 以下のいずれかを満たしたら即座に `autoCalHold = false` にして復帰へ移行：
     - タイムアウト超過（`now >= autoCalHoldUntil`）
     - 自動較正機能が無効化された
     - HMD 追跡が途切れた（`!observation.valid`）
     - VRChat セッションが終了・切り替わった（`vrchatSessionReset`）
     - プレイスペース原点リセットや手動キャンセルが発生した
3. **終了（`CalibrationCompleted` 受信時）**
   - `autoCalHold = false`、`autoCalJustEnded = true` として復帰補間を起動。
4. **出力の差し替えと補間適用**
   - 通常トラッキングの計算（`solver->step`）は裏で回し続けて内部状態を破綻させず、**送信直前のフレームのみ理想 T ポーズで上書き**する。
   - **保持中は補間を掛けない**（VRChat 確定瞬間に中途半端な座標を読ませない）。
   - **解除直後に `recovery.resume(last)` を呼び、通常フレームに対して 0.65 秒の補間を適用する**。

```cpp
// 保持判定と送信直前の差し替え（src/app.cpp の骨格）
const bool holdActive = calRes.holdActive || (autoCalHold && solver && !upright);

if ((calRes.justEnded || autoCalJustEnded) && !holdActive && haveLast) {
    recovery.resume(last); // T ポーズ最終送信フレームを補間起点に保存
}

if (holdActive && solver && !upright) {
    if (auto calPose = triggerCal.evaluateCalibrationPose(in, settings)) {
        body = *calPose;
    }
}

Frame f = session->encodeFrame(body, universe);
if (!holdActive) {
    recovery.apply(f, dt); // 0.65秒 Smoothstep + 最短経路 NLerp
}
last = f;
haveLast = true;
session->publishOutput(f, body, settings);
```

### 復帰補間（0.65 秒 Smoothstep + NLerp）

[src/recovery.hpp](../src/recovery.hpp) の実装です。回転補間ではクォータニオン内積が負の場合に符号を反転し、遠回り回転（360° 近く回る現象）を防ぎます。

```cpp
inline Quat blendRotation(Quat a, Quat b, double k) {
    if (a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z < 0)
        b = { -b.w, -b.x, -b.y, -b.z };
    Quat q {
        a.w + (b.w - a.w) * k,
        a.x + (b.x - a.x) * k,
        a.y + (b.y - a.y) * k,
        a.z + (b.z - a.z) * k,
    };
    const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return { q.w / norm, q.x / norm, q.y / norm, q.z / norm };
}

class Recovery {
public:
    void resume(const Frame& last) {
        start = last.poses;
        progress = last.valid ? 0.0 : 1.0;
    }
    void apply(Frame& frame, double dt) {
        if (progress >= 1.0)
            return;
        progress = std::min(1.0, progress + std::clamp(dt, 0.0, 0.05) / 0.65);
        double k = progress * progress * (3.0 - 2.0 * progress); // Smoothstep
        for (size_t i = 0; i < start.size(); ++i) {
            auto& target = frame.poses[i];
            target = { blend(start[i].p, target.p, k), blendRotation(start[i].q, target.q, k) };
        }
    }
private:
    std::array<Pose, 5> start { };
    double progress = 1.0;
};
```

---

## 6. 応用・補完パターン（他プロジェクトで役立つ工夫）

### 応用 A：VRChat 較正と自ツール側基準登録の「同時較正」（遅延コミット）

VRChat の FBT 確定と同じトリガー操作で、自ツール側の基準（例：正面方向、床面、ベッドの向きなど）も 1 回で同時登録したい場合、**トリガー検知の瞬間に即座に通常トラッキングへ戻してはいけません**。VRChat 側が確定処理でトラッカー座標を読み終える前にポーズが崩れてしまうためです。

`poyasimu-track` では以下のように **遅延コミット（650 ms または `CalibrationCompleted` 先着）** を使っています（[src/app.cpp](../src/app.cpp#L607-L658), [L727-L736](../src/app.cpp#L727-L736)）：

1. T ポーズ保持中（`autoCalHold` 等）に両手ジェスチャー＋両トリガーを検知したら、基準値を `pendingBed` に一時保存し、`pendingBedCommitAt = now + 650ms` をセットする。**この時点ではまだ T ポーズを送り続ける**。
2. 次のうち **先に到達した方** で `commitPendingBed()` を実行し、新基準で通常トラッキングへ補間復帰する：
   - VRChat ログから `CalibrationCompleted` を受信した
   - `650 ms` のフォールバックタイマーが満了した（ログが取れない環境でも必ず確定する）

### 応用 B：ログが使えない環境向けの手動 Arm + トリガー浅押しステートマシン

ログディレクトリにアクセスできない環境（別 PC 配信など）や、手動で 1 回だけ許可したい場合向けに、以下のステートマシン（[src/trigger_cal.hpp](../src/trigger_cal.hpp) / [src/trigger_cal.cpp](../src/trigger_cal.cpp)）を併用できます。

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Armed : 手動 Arm (60s 有効期限)
    Armed --> Idle : 期限切れ / キャンセル / 安全ガード
    Armed --> Holding : トリガー浅押し (>= 0.15) またはタッチ<br/>※Arm時に押下済みなら一度離すまで待機
    Holding --> ReleaseGrace : トリガーを離す (750ms 猶予)
    Holding --> Idle : 最長保持 15s 到達 (lockedUntilRelease) / 猶予0ms / 安全ガード
    ReleaseGrace --> Holding : 猶予内に再押下 (最長15s起算は延長しない)
    ReleaseGrace --> Idle : 750ms 経過 / 最長15s 先着 / 安全ガード
```

**誤発火を防ぐ 5 つのガード**：

- **通常プレイ保護**：`Idle` 中のトリガー入力は完全無視する（ワンショット実行）。
- **押下中 Arm 保護**：`arm()` 時点で既にトリガーが押されている場合は `waitingForRelease = true` とし、一度離すまで `Holding` に入らない。
- **浅押し先行**：閾値を `0.15`（またはタッチ）と VRChat の確定（深押し）より浅くすることで、確定操作の直前に確実に理想 T ポーズへ揃う。
- **離した後の猶予（750 ms）**：トリガーを離した直後の VRChat 側確定処理が完了するまで T ポーズを維持する。
- **最長保持上限（15 s）**：`ReleaseGrace` 中に再押下しても最初の `holdStartedAt` を延長せず、`15 s` と `750 ms` 猶予では **先着期限が勝つ**。上限到達時にまだ押されていれば `lockedUntilRelease = true` とし、離すまで再発火させない。

### 応用 C：OpenXR ヘッドレス環境でのトリガー取得（VRChat OSC 受信フォールバック）

Monado / WiVRn などの OpenXR ヘッドレスセッション（`XR_MND_headless`）では、フォアグラウンドの VRChat にアクション入力フォーカスが奪われ、`xrSyncActions` が `XR_SESSION_NOT_FOCUSED` になってトリガー値が読めない場合があります。

この場合、VRChat の OSC 出力（既定 `127.0.0.1:9001`）を UDP でリッスンし、以下のアバターパラメータをトリガー補助入力としてフォールバック利用できます（[src/osc.cpp](../src/osc.cpp#L350-L394), [src/openxr_runtime.cpp](../src/openxr_runtime.cpp#L523-L530)）：

- `/avatar/parameters/GestureLeftWeight`（float `0.0..1.0`）
- `/avatar/parameters/GestureRightWeight`（float `0.0..1.0`）
- 変換目安：`touched = weight > 0.02f`、`clicked = weight >= 0.90f`（最終受信から 10 秒で失効）

### 応用 D：VRChat OSC Trackers 出力時の座標系変換（参考）

VRChat OSC Trackers（既定 `127.0.0.1:9000`）へ送る場合は、OpenVR / OpenXR の右手系（`+X` 右、`+Y` 上、`-Z` 前）から Unity 左手系（`+X` 右、`+Y` 上、`+Z` 前）へ変換します（[src/osc.cpp](../src/osc.cpp#L135-L186)）。

- 位置：`{ p.x, p.y, -p.z }`
- 回転：相似変換 `U = M * R_rh * M`（`M = diag(1, 1, -1)`）を行い、Unity のオイラー角順序 `Ry(y) * Rx(x) * Rz(z)`（度単位）へ分解。`cos(x) <= 1e-6` のジンバルロック時は `z = 0` として `y = atan2(-u20, u00)` へ吸収する。
- 送信アドレス：
  - `/tracking/trackers/1..5/position`・`rotation`（腰・左膝・右膝・左足・右足）
  - `/tracking/trackers/head/position`・`rotation`（実 3D HMD 姿勢）

---

## 7. 実装時の検証チェックリスト

他プロジェクトへ移植した際は、少なくとも以下のケースを自動テストまたはログ再生で確認してください（参考実装：[tests/trigger_calibration.cpp](../tests/trigger_calibration.cpp)）。

- [ ] **初回 EOF シーク**：既存ログに過去の `Preparing for calibration` / `Initialize SixPoint Avatar` があっても起動直後に誤発火しないこと
- [ ] **ログローテーション**：VRChat 再起動で新しい `output_log_*.txt` が作られたとき、新ファイルの先頭からイベントを拾えること
- [ ] **リロード中 `isRemeasure:True` の無視**：`Initialize Limb` → `isRemeasure:True` → `CacheComponents:` → `Initialize SixPoint` のバーストで `CalibrationCompleted` が誤発火せず、`CalibrationPreparing` になること
- [ ] **孤立 `isRemeasure:True` の確定**：単独の `isRemeasure:True` 出力から 150 ms 未満では未発火、150 ms 以上経過で `CalibrationCompleted` が発火すること
- [ ] **HMD Pitch/Roll 非連動と `/head` 3D 維持**：T ポーズ中に頭を上下左右に傾けても足・腰トラッカーが水平直立を保ち、かつ `Head` は実 HMD 回転を維持すること
- [ ] **テンプレート不変性**（採用時）：任意の HMD 位置・Yaw で保存したテンプレートが、別の部屋位置・Yaw でも相対関係を保って再現されること
- [ ] **安全ガードと補間復帰**：HMD 喪失・VRChat 終了・タイムアウトで確実に解除され、解除直後にワープせず 0.65 秒かけて通常姿勢へ補間されること

---

## 関連ソースファイル（本リポジトリ内）

- ログ監視・パーサ：[src/vrchat_log.hpp](../src/vrchat_log.hpp) / [src/vrchat_log.cpp](../src/vrchat_log.cpp)
- 理想 T ポーズ生成：[src/solver.hpp](../src/solver.hpp) / [src/solver.cpp](../src/solver.cpp#L431-L456)
- トリガー較正ステートマシン・テンプレート保存：[src/trigger_cal.hpp](../src/trigger_cal.hpp) / [src/trigger_cal.cpp](../src/trigger_cal.cpp)
- 補間復帰：[src/recovery.hpp](../src/recovery.hpp)
- メインループ統合・同時較正：[src/app.cpp](../src/app.cpp#L597-L781)
- OSC 送信・座標変換・受信フォールバック：[src/osc.hpp](../src/osc.hpp) / [src/osc.cpp](../src/osc.cpp)
- 自動テスト：[tests/trigger_calibration.cpp](../tests/trigger_calibration.cpp) / [tests/osc.cpp](../tests/osc.cpp)
