# アーキテクチャ

## ディレクトリ構成

```
kalman-filter-tracking/
├── PROMPT.md           # 要求仕様
├── README.md           # プロジェクト概要
├── Dockerfile          # コンテナイメージ定義
├── docker-compose.yml  # コンテナ実行設定
├── .gitignore          # 除外ファイル設定
├── doc/                # ドキュメント
│   └── architecture.md
└── src/
    ├── index.html      # メインページ
    ├── style.css       # スタイルシート
    ├── kalman.js       # カルマンフィルタ実装
    ├── app.js          # アプリケーションロジック
    └── summary.html    # プロンプト要約ページ
```

## 使用ライブラリ一覧

| ライブラリ | バージョン | 用途 |
|-----------|-----------|------|
| なし | - | バニラJSで実装 |

外部ライブラリは使用せず、HTML/CSS/JavaScriptのみで実装。

## コンテナレベルのデータフロー

```mermaid
flowchart LR
    Browser["Browser\n(User)"]
    Nginx["nginx:alpine\n(Port 8888)"]

    Browser -->|"HTTP Request\n(Port 8888)"| Nginx
    Nginx -->|"Static Files\n(HTML/CSS/JS)"| Browser
```

## モジュールレベルのデータフロー

```mermaid
flowchart TB
    subgraph Browser
        HTML["index.html"]
        CSS["style.css"]
        Kalman["kalman.js\nKalmanFilter2D Class"]
        App["app.js\nApplication Logic"]
        Canvas["Canvas API"]

        HTML --> CSS
        HTML --> Kalman
        HTML --> App
        App --> Kalman
        App --> Canvas
    end

    Mouse["Mouse Events"] --> App
    App -->|"Noisy Position"| Kalman
    Kalman -->|"Predicted Position"| App
    Kalman -->|"Estimated Position"| App
    Kalman -->|"Covariance Matrix"| App
```

## カルマンフィルタの処理フロー

```mermaid
sequenceDiagram
    participant User as User (Mouse)
    participant App as app.js
    participant KF as KalmanFilter2D

    User->>App: Mouse Move Event
    App->>App: Add Gaussian Noise
    App->>KF: predict()
    KF-->>App: Predicted State (x, y, vx, vy)
    App->>KF: update(noisyX, noisyY)
    KF-->>App: Estimated State
    App->>App: Update Trail & Error History
    App->>App: Render Canvas
```

## カルマンフィルタの状態空間モデル

### 状態ベクトル

$$
\mathbf{x} = \begin{bmatrix} x \\ y \\ v_x \\ v_y \end{bmatrix}
$$

- x, y: 位置
- vx, vy: 速度

### 状態遷移行列 (F)

$$
\mathbf{F} = \begin{bmatrix}
1 & 0 & \Delta t & 0 \\
0 & 1 & 0 & \Delta t \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

### 観測行列 (H)

$$
\mathbf{H} = \begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & 0 & 0
\end{bmatrix}
$$

位置のみ観測、速度は直接観測できない。

### アルゴリズム

1. **予測ステップ**
   - 状態予測: $\hat{\mathbf{x}}^- = \mathbf{F}\hat{\mathbf{x}}$
   - 共分散予測: $\mathbf{P}^- = \mathbf{F}\mathbf{P}\mathbf{F}^T + \mathbf{Q}$

2. **更新ステップ**
   - カルマンゲイン: $\mathbf{K} = \mathbf{P}^-\mathbf{H}^T(\mathbf{H}\mathbf{P}^-\mathbf{H}^T + \mathbf{R})^{-1}$
   - 状態更新: $\hat{\mathbf{x}} = \hat{\mathbf{x}}^- + \mathbf{K}(\mathbf{z} - \mathbf{H}\hat{\mathbf{x}}^-)$
   - 共分散更新: $\mathbf{P} = (\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}^-$

## パラメータの影響

| パラメータ | 小さい値 | 大きい値 |
|-----------|---------|---------|
| Process Noise (Q) | 予測を信頼、スムーズだが遅延 | 観測に追従、応答性高いがノイジー |
| Measurement Noise (R) | 観測を信頼、ノイズに敏感 | 予測を信頼、スムーズだが遅延 |
