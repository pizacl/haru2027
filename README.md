# haru2027

![MuJoCoで独ステ機が補給球を運び、37.028秒でポゼッションを達成する様子（3倍速）](assets/haru2027.gif)

Astra 6.3 だけで関東春ロボコン2027の競技課題をクリアできるか、[MuJoCoを使ったシミュレーション](ARCHITECTURE.md)で検証します。

## 環境構築

GitとDocker Composeを用意し、フィールドを含むリポジトリを取得してイメージをビルドします。

```bash
git clone --recurse-submodules https://github.com/pizacl/haru2027.git
cd haru2027
docker compose build match
```

## 実行方法

自動で試合を実行し、最後に `POSSESSION` と表示されればクリアです。

```bash
docker compose run --rm match
```

WebGUIで走行を見るには、起動後に [localhost:8765](http://localhost:8765) を開き、`P` キーで自動走行を開始します。

```bash
docker compose up -d webgui
```

WebGUIを停止します。

```bash
docker compose stop webgui
```
