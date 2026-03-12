# Kalman Filter Tracking

マウスカーソルの位置をカルマンフィルタで追跡し、ノイズ除去の仕組みを可視化するWebアプリケーション。

## Features

- マウス位置にノイズを加えた観測値の表示
- カルマンフィルタによる推定位置の表示
- 予測ステップと更新ステップの色分け可視化
- 共分散楕円による不確かさの可視化
- プロセスノイズ・観測ノイズのリアルタイム調整
- 軌跡の履歴表示
- 推定誤差のリアルタイムグラフ

## Quick Start

```bash
docker compose up -d
```

ブラウザで http://localhost:8888 にアクセス。

## Controls

| Control | Description |
|---------|-------------|
| Process Noise (Q) | システムの予測誤差。大きいほど観測値に追従 |
| Measurement Noise (R) | 観測誤差。大きいほど予測値を信頼 |
| Show Covariance Ellipse | 不確かさの範囲を楕円で表示 |
| Show Trail | 軌跡の履歴を表示 |

## Legend

- **赤 (Measured)**: ノイズを含む観測値
- **シアン (Predicted)**: 予測ステップの推定位置
- **青 (Estimated)**: 更新ステップ後の推定位置

## Documentation

詳細なドキュメントは `doc/` ディレクトリを参照。

## License

MIT
