# ぽやしみゅとらっく (poyasimu-track)

> [!NOTE]
> **ベータ開発段階（Beta）** です。仕様や設定項目は今後変更される可能性があります。Windows（SteamVR）および Linux（SteamVR / Monado / WiVRn）に対応しています。

HMD と左右コントローラーから V 睡用の姿勢を 60 Hz で推定し、腰・左膝・右膝・左足・右足の 5 台の仮想トラッカーを出力するツールです（アバターの改変は不要）。現在は **Monado / WiVRn（OpenXR 入力 + VRChat OSC 出力）** および **SteamVR（OpenVR 仮想ドライバー）** に対応しています。

## 主な特徴

- **Monado / WiVRn 環境対応（OpenXR 入力 + VRChat OSC 出力）**：`XR_MND_headless` 拡張経由で OpenXR から HMD・左右コントローラー姿勢を取得し、VRChat OSC Trackers（既定 `127.0.0.1:9000`）へ 5 トラッカー＋頭基準を送信（Monado 仮想トラッカーデバイスとしてのネイティブ出力ではなく VRChat OSC 出力方式。WayVR 等のスペースドラッグにもリセットせず追従）
- **VRChat「Calibrate FBT」同時較正ワークフロー**：VRChat ログと連動して自動で T ポーズへ切り替え、長座で両腕を足側へ伸ばして両トリガーを引くだけで VRChat の FBT 較正とベッド位置・向きの登録を同時に完了
- **自然な寝姿勢・座位追従**：頭の傾きに連続連動する寝返り（`roll_mode = angle` / 従来の横移動判定 `shift` も切替可）、仰向け／横寝の接地補正、座位での左右の腰・胸の捻り、前屈時の腰・足固定
- **デスクトップ Web UI & 内蔵シミュレーター**：HMD なしでブラウザ（`http://127.0.0.1:8765`）から 3D スケルトン確認・設定のライブ調整・シナリオ検証が可能

## Monado / WiVRn（OpenXR + VRChat OSC Trackers）で使う

Monado / WiVRn 環境では SteamVR ドライバー登録は不要です。`poyasimu-track run` は既定の `--backend auto` で `XR_MND_headless` 対応ランタイム（Monado / WiVRn）を優先検出し、OpenXR から HMD・左右コントローラー姿勢を取得して VRChat OSC Trackers（既定 `127.0.0.1:9000`）へ送信します。

1. 初回のみ体格（身長・長座時の床から目までの高さ）を設定します（例：身長 1.63 m、座高 0.68 m）。Web UI からもいつでも変更できます。
   ```sh
   "$track" settings set height_m 1.63
   "$track" settings set seated_eye_height_m 0.68
   ```
2. VRChat 側のアクションメニュー（Options → OSC）で **OSC を有効** にします。
3. Monado / WiVRn と VRChat を起動した状態で次を実行します（明示指定は `--backend openxr`、カスタムマニフェスト環境では `XR_RUNTIME_JSON=...` を指定）。
   ```sh
   "$track" run --ui --open
   ```
4. ベッドに長座して足側を向き、VRChat で **Calibrate FBT** を開きます。**両腕を足側へまっすぐ前に突き出したまま左右のトリガーを引いて確定**すると、VRChat の FBT 較正とベッド位置・向きの登録が 1 回で同時に完了し、自動で寝姿勢トラッキングへ移行します。
   - 位置や向きを合わせ直したいときも、同じく VRChat で **Calibrate FBT** を開くと自動で T ポーズに切り替わるため、腕を前に伸ばして両トリガーで確定するだけで再登録できます（腕を横に広げた通常の T ポーズで確定した場合は元のベッド位置を保持します）。
5. 送信スロットは `/tracking/trackers/1`（腰）・`2`（左膝）・`3`（右膝）・`4`（左足）・`5`（右足）および `/tracking/trackers/head`（頭基準・`osc_send_head` で切替可）です。OpenXR ヘッドレスセッションへアクション入力がフォーカスされない環境では、VRChat の OSC 出力（既定 `127.0.0.1:9001` の `GestureLeftWeight` / `GestureRightWeight`）をトリガー補助入力として自動で読み取ります（他アプリとポートが競合する場合は `osc_recv_port = 0` で無効化できます）。

## SteamVR での初回の登録

このワークスペースには実行用の一式が `build/install` にあります。以下はとらっくのプロジェクトルートで実行します。SteamVRの `vrpathreg` の `show` に同じ場所の `poyasimu` があれば登録済みです。

**Windows (PowerShell)**:

```powershell
$track = "$PWD\build\install\bin\poyasimu-track.exe"
$driver = "$PWD\build\install\share\poyasimu-track\steamvr"
& "C:\Program Files (x86)\Steam\steamapps\common\SteamVR\bin\win64\vrpathreg.exe" adddriver $driver
```

**Linux**:

```sh
track="$PWD/build/install/bin/poyasimu-track"
driver="$PWD/build/install/share/poyasimu-track/steamvr"
"$HOME/.local/share/Steam/steamapps/common/SteamVR/bin/vrpathreg.sh" adddriver "$driver"
```

ドライバーを登録したらSteamVRを再起動します。体格の設定は初回に行います。第1引数は身長（m）、任意の第2引数は長座したときのマットレス表面からHMDの中心までの高さ（m）です。以下は身長1.70 m、座面からHMDまで0.80 mの例です。

```sh
"$track" calibrate 1.70 0.80
```

第2引数を省略すると、身長1.70 mにつき0.80 mとして座面からの高さを見積もります。以前の2点登録がある場合はその身長を引き継ぎます。ベッドの位置と向きは、その回のコントローラー操作で決まります。

## VRChatで使う

1. SteamVRでHMDと左右のコントローラーを接続し、`"$track" run` を起動します。最初はHMDの高さに合わせた直立の較正姿勢を出します。SteamVRの「トラッカーの管理」で `waist`、`left_knee`、`right_knee`、`left_foot`、`right_foot` を腰・左右の膝・左右の足に割り当てます。
2. ベッドに長座し、足側を向きます。VRChatの「Calibrate FBT」で腕を横に広げ、Tポーズで左右のトリガーを握ってVRChatの較正を確定し、両方を離します。[VRChatのFBT較正操作](https://docs.vrchat.com/docs/full-body-tracking)
3. 座ったまま**両手を足先の方向へまっすぐ伸ばし、もう一度左右のトリガーを握ります**。HMDの真下を位置の基準、HMDから両手の中点へ向かう水平方向を足側として登録し、そのまま長座の追跡に移ります。その後は横になったり、寝返りを打ったりできます。

とらっくの再起動、HMDの切断、SteamVRから通知された原点変更の後は、もう一度長座で両手を前に伸ばして登録します。接続中に位置や向きがずれて見えるときは、別の端末で `"$track" standing` を実行すると合わせ直せます。

両方のコントローラーを枕元に置くときは `"$track" hands off`、持ち直したら `"$track" hands on` を実行します。片手だけ使う場合は `hands left` または `hands right` を選べます。長座で登録するときはどの設定でも両手を使います。膝の曲げ具合は `"$track" curl 0.45` で調整します。範囲は0〜1で、大きいほど深く曲がります。体格と操作設定は `~/.config/poyasimu-track`（または `$XDG_CONFIG_HOME/poyasimu-track`）に保存します。

## HMD内でスケルトンを確認する

SteamVRを起動した状態で、次の2つを別々の端末で実行します。どちらもとらっくのプロジェクトルートからの例です。

```sh
# 端末1
build/install/bin/poyasimu-track run

# 端末2
../xr-skeleton-overlay/target/release/xr-skeleton-overlay
```

正面を向くと、斜め右前に頭・胸・腰を結ぶ緑の線と、腰から膝を通って足まで伸びる左脚（水色）・右脚（オレンジ）が実寸で表示されます。長座での登録が成功すると、直立の較正姿勢から、両脚が登録した方向へ伸びた姿勢に切り替わります。寝返りを打つと、左右の膝の高さや足の動きを見比べられます。

直立の `standing`、寝姿勢の `tracking`、記録付きの `run --record` で確認できます。ビューアは後から開いたり再起動したりできます。HMDの追跡が途切れると表示が消え、復帰すると腰・膝・足はSteamVRに送る位置と同じ補間で動きます。[ビューアのビルドと起動手順](../xr-skeleton-overlay/README.md)

## デスクトップで状態確認・開発用シミュレーターを使う

HMDを被らずにブラウザ上で3Dスケルトン・3面図、Solver内部変数（寝返り証拠・長座判定・横移動閾値）、リアルタイム波形、設定の調整を確認できます。

```sh
# 開発用スタンドアロン起動（HMD / SteamVR不要・内蔵シミュレーター付き）
"$track" ui --open

# 実機実行と同時にUIサーバーを起動（実機接続中は自動で実機表示に切り替わります）
"$track" run --ui --open

# 稼働中の状態を端末から確認
"$track" status
"$track" status --json
```

既定では `http://127.0.0.1:8765` で待機します。`--port 0` で空きポート自動割当、`--ui-dir ui` で編集中のHTML/CSS/JSをリビルドなしで配信できます。`ui` モードではプリセットシナリオ8種（顔だけ回転・枕直し・左右寝返り・長座ヒステリシス・追跡喪失復帰・トリガー式FBT較正など）と手動スライダーで `Solver`・`Recovery`・トリガー較正の挙動をそのまま検証できます。

## VRChat側でトリガーを引くだけのFBT再較正

追跡中（ベッド登録済み）にVRChatの **Calibrate FBT** をやり直す際、端末で `standing` に切り替えずにトリガー操作だけで一時的に較正姿勢を出力できます。

1. VRChatで **Calibrate FBT** を開きます。`cal_auto_arm_vrchat_log` が有効な場合は、VRChatの `output_log_*.txt` に `Preparing for calibration` 等が出たタイミングで自動的に1回分の較正出力が許可（Armed）されます。手動で1回だけ許可する場合は `"$track" cal arm` またはデスクトップUIの「1回許可 (Arm)」を使います。
2. 較正画面で両手のトリガーに触れるか浅く引くと、送信直前の5トラッカー出力が較正姿勢（既定は身長基準の直立姿勢、`cal_pose_source` で保存テンプレートにも切替可）へ即座に切り替わります。HMDと手はライブ入力のまま維持され、ベッド登録も失われません。
3. VRChat側でトラッカー表示が揃ったのを見て、そのままトリガーを深く引いてVRChatの確定操作を行います。
4. トリガーを離すと解除猶予（既定 750 ms、最初の開始から最長 15 秒の先着期限）の後に通常待機へ戻り、0.65 秒の補間でライブ寝姿勢追跡に復帰します。

```sh
# 稼働中の run に対するトリガー較正操作
"$track" cal arm         # 1回だけ較正出力を許可
"$track" cal cancel      # 許可・保持を即時解除
"$track" cal save-pose   # 現在のHMD基準5トラッカー姿勢を calibration_pose.json に保存
"$track" cal clear-pose  # 保存テンプレートを削除
```

通常プレイ中に誤発火しないよう、待機（Idle）中のトリガー操作は無視され、許可時点で既に押されているトリガーは一度離すまで開始しません。トリガー方式（`cal_trigger_mode`）、片手/両手（`cal_trigger_hands`）、浅押し閾値（`cal_trigger_threshold`）、解除猶予（`cal_release_grace_ms`）、VRChatログ保存先（`vrchat_log_dir`）はすべて `settings.json` およびデスクトップUIからライブ調整できます。

> [!TIP]
> VRChat ログ監視による自動 T ポーズ切替〜確定検知（150 ms 孤立デバウンス）〜補間復帰の仕組みを他プロジェクトでも再利用できるようまとめた設計・実装ドキュメントは [docs/vrchat-auto-calibration-tpose.md](docs/vrchat-auto-calibration-tpose.md) を参照してください。

### 設定の管理と項目の追加

設定は Windows では `%APPDATA%\poyasimu-track\settings.json`、Linux では `$XDG_CONFIG_HOME/poyasimu-track/settings.json`（既定 `~/.config/poyasimu-track/settings.json`）に統合保存されます（`settings.json` が無い場合は従来の `body`・`bed`・`curl`・`hands`・`mode` ファイルから自動で引き継ぎます）。`POYASIMU_CONFIG_DIR` で保存先を上書きできます。

```sh
"$track" settings
"$track" settings get curl
"$track" settings set curl 0.60
"$track" settings reset curl
```

設定項目を増やす場合は [settings.hpp](src/settings.hpp) の `Settings` 構造体にフィールドを追加し、[settings.cpp](src/settings.cpp) の `settingSpecs()` に1エントリ足すだけで、永続化・バリデーション・CLI `settings`・`/api/settings` スキーマ・デスクトップUIのコントロールが自動生成されます。

## 姿勢と接続の確認

首を中心に顔を回したときのHMDの弧を差し引き、頭の傾きと持続した横移動が揃うと寝返りとして扱います。腰、上側の膝、足の順に滑らかに追従します。寝面から頭を少し持ち上げた場合と上体を起こした場合を分けるため、長座へ入る高さと寝姿勢に戻る高さに差を設けています。姿勢の内部表現は頭・胸・腰・両膝・両足の7点です。顔と接地姿勢を分ける挙動と横向きの左右差はSupineの「ごろ寝システム」と添付シミュレーションを参考にしています。[Supine作者の操作説明](https://booth.pm/ja/items/2886739)・[姿勢の遷移](https://github.com/minminmean/Supine/blob/043867ae0ab874232bac5a02b4387c98e206b05c/Packages/minminmean.supine/Editor/Supine/PosePack/SupinePoseInjector.cs#L173)

仰向けから顔だけ隣へ向ける、左右へ寝返りをする、枕を直すため頭を持ち上げる、長座になる、の順で試します。両手を使う状態と両手を置く状態の両方で、腰や接地している足の横ずれ、膝の跳ね、意図しない長座への切替を見ます。

一晩のテストには通常の `run` の代わりに記録付きで起動します。CSVは新しいファイル名を指定します。

```sh
"$track" run --record night.csv
```

1秒ごとにサンプル数、HMDや使用中の手の欠測数、ドライバーへの送信失敗回数、最後に追跡できた腰と両足の位置、腰・膝・足の最大1フレーム移動量（m）を記録します。8時間の開始・終了時に同じ姿勢を取り、静止中の足位置を比較します。途中でコントローラーを切断し、別にHMDの位置追跡を一度失わせて復帰させます。HMDの追跡喪失中は5台の登録を保ち、復帰時は最後に送った姿勢から0.65秒かけて補間します。

## ソースからビルドする

OpenVR SDKの `headers/openvr.h`、`headers/openvr_driver.h` と、Windows では `lib/win64/openvr_api.lib`・`bin/win64/openvr_api.dll`、Linux では `lib/linux64/libopenvr_api.so` を使います。SDKはビルド時に `-DOPENVR_SDK=...` で指定でき、Linkと別の場所に置けます。

**Windows (Visual Studio 2022 + CMake / PowerShell)**:

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DOPENVR_SDK="C:/path/to/openvr"
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
cmake --install build --config Release --prefix "$PWD\build\install"
```

**Linux**:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DOPENVR_SDK=/path/to/openvr
cmake --build build
ctest --test-dir build --output-on-failure
cmake --install build --prefix "$PWD/build/install"
```

テストは左右の寝返り、顔だけの回転、長座、前屈、追跡復帰、VRChat ログ連動較正、OSC 変換を再生します。60 Hzで8時間静止するケースと、8時間に48回の寝返りと追跡中断を入れるケースを別々に検証します。ドライバー接続テストは実際の共有ライブラリとローカルソケット、模擬SteamVRホストを使います。実機のSteamVRを終了した状態で実行してください。

## 依存ライブラリとライセンス

本プロジェクト本体のソースコードおよび UI アセットはすべて自作コードで構成されており、コピーレフト（GPL / LGPL / MPL）依存を含みません。

- **本体ライセンス**：MIT License（[LICENSE](LICENSE)）
- **外部リンク依存（リポジトリ非同梱）**：
  - [OpenXR Loader](https://github.com/KhronosGroup/OpenXR-SDK)（Apache-2.0・任意）：Monado / WiVRn バックエンド用
  - [Valve OpenVR SDK](https://github.com/ValveSoftware/openvr)（BSD-3-Clause）：SteamVR バックエンドおよび仮想ドライバー用（ビルド時に `-DOPENVR_SDK=...` で指定、`cmake --install` 時に `OPENVR-LICENSE` を同梱）
