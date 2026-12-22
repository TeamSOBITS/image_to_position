<a name="readme-top"></a>

[JP](README.md) | [EN](README_en.md)

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

# Image to Position

## 概要

画像認識によって検出された結果(BoundingBox, Keypoints, Masks)を元に、点群を重ね合わせることで3次元座標(TF)化するパッケージです。

RGB-Dカメラの点群(sensor_msgs/PointCloud2)と画像認識結果を用いて、物体やキーポイントの3次元座標を推定します。
本パッケージはROS 2の**Lifecycle Node**として実装されており、標準的なROS 2のライフサイクル管理コマンドで制御可能です。

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


## セットアップ

ここで，本リポジトリのセットアップ方法について説明します．

### 環境条件

まず，以下の環境を整えてから，次のインストール段階に進んでください．

| System  | Version |
| ------------- | ------------- |
| Ubuntu | 24.04 (Noble Numbat) |
| ROS | Jazzy Jalisco |
| Python | 3.12 |

> [!NOTE]
> `Ubuntu`や`ROS`のインストール方法に関しては，[SOBITS Manual](https://github.com/TeamSOBITS/sobits_manual#%E9%96%8B%E7%99%BA%E7%92%B0%E5%A2%83%E3%81%AB%E3%81%A4%E3%81%84%E3%81%A6)を参照してください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### インストール方法

1. ROSの`src`フォルダに移動します．
   ```sh
   $ cd ~/colcon_ws/src
   ```
2. 本レポジトリをcloneします．
   ```sh
   $ git clone -b jazzy-devel https://github.com/TeamSOBITS/image_to_position.git
   ```
3. 必要な依存パッケージをインストールします．
   ```sh
   cd image_to_position/
   bash install.sh
   ```
4. パッケージをコンパイルします．
   ```sh
   colcon build --symlink-install
   ```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


## 実行・操作方法
本パッケージはROS 2のLifecycle Nodeとして動作します。起動後、`unconfigured`状態から`active`状態に遷移させることで処理が開始されます。

### ノードの起動とライフサイクル制御
例: `bbox_to_3d`ノードの起動
```sh
# ノードの起動 (Active状態で起動しない場合)
ros2 run image_to_position bbox_to_3d

# ライフサイクル状態の確認
ros2 lifecycle get /bbox_to_3d

# 設定 (Configure)
ros2 lifecycle set /bbox_to_3d configure

# 起動 (Activate)
ros2 lifecycle set /bbox_to_3d activate
```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### 測位モード
モードは，深度の取得元と，各検出を1つの3次元位置にする方法の2つを決めます．

| | `point_cloud` / `depth_image` | `point_cloud_fast` / `depth_image_fast` |
|---|---|---|
| `bbox_to_3d` | BBox内の点をユークリッドクラスタリングし，BBox中央1/3の深度中央値の点に最も近いクラスタを選択．サイズはそのクラスタの範囲 | 1点のみ：BBox中心，無効ならBBox上の3x3格子の最初の有効点．サイズは `2 * noise_point_cloud_range` |
| `keypoint_to_3d` | 各キーポイント周りの `keypoint_patch_size` パッチで深度が中央値の点 | キーポイントの画素そのもの |
| `mask_to_3d` | マスク内の点の最大ユークリッドクラスタの重心．サイズはそのクラスタの範囲 | マスク内の点の軸ごとの中央値（クラスタリングなし）．サイズは `2 * noise_point_cloud_range` |

- **高速モードは軽量**（ボクセルフィルタ・クラスタリングなし）ですが頑健性は低くなります．`bbox_to_3d` ではBBox中心が背景を見ている，または深度がない場合，誤った点になるか出力されません．`mask_to_3d` では背景にはみ出したマスク画素により位置が少しずれます．
- **深度の欠損上のキーポイント**：全キーポイントモードで，パッチの半分未満にしか深度がない場合，パッチを拡大します（2倍ずつ，`keypoint_patch_size` の半径の4倍まで）．
- **キーポイントは画素**：キーポイントの画素が体の部位の奥を見ている場合はその点になります．どのモードでも判別できません．
- **`point_cloud` と `depth_image`**：点群が画像と同じ画素グリッドなら同じ結果です．RealSenseでは整列深度と `depth_image` を使用してください．ドライバの整列点群は深度センサのグリッド上にあり，数cmずれます．

### パラメータ設定 (Spatial Clipping)
点群処理の最適化のため、PCLの設定を行います。[config](./config/)フォルダにあるyamlファイルを編集してください。


- `base_frame_name`:
  base_frame_nameは3次\元化する上で何を基準フレームとして座標を得るかです．\
  ロボットの座標を基準にする場合，base_footprintとなる．\
  ロボットの足元の中心を原点(0,0,0)として各認識した物体の3次元座標を生成します．

- `bbox_topic_name`:\
  bbox_topic_nameはBoundingBoxのトピック名です．
  具体的には，sobits_interfaces/BoundingBoxes型のメッセージが飛んでいるトピック名を指定する．\
  これはSOBITSが独自に作ったカスタムROSメッセージであるためsobits_interfacesをgit cloneしてある必用があります．\
  しかし，このパッケージに依存しているパッケージのinstall.shで既にgit cloneされているはずです．

- `cloud_topic_name`:\
  cloud_topic_nameは点群のトピック名です．
  具体的には，sensor_msgs/PointCloud2型のメッセージが飛んでいるトピック名を指定する．\
  BoundingBoxの情報から，その領域に点群を飛ばします．
  そのとき，物体の距離感とともに点群のクラス分けを行い位置を取得します．

- `positioning_detection_mode`:\
  深度の取得元です．`point_cloud`（デフォルト）または `depth_image` を指定し，それぞれに `_fast` 版があります．\
  `point_cloud` は整列点群を画素で参照するため，点群が検出器の画像と同じ画素グリッドである必要があります．\
  `depth_image` は深度画像とそのカメラ情報で画素を逆投影します．\
  3ノードとも `point_cloud_fast`・`depth_image_fast` も指定できます（[測位モード](#測位モード)を参照）．`fast_point` は `point_cloud_fast` の旧名（非推奨）です．\
  RealSenseでは，検出器が見るカラー画像と一致するよう `aligned_depth_to_color/image_raw` と `color/camera_info` を使用してください．

- `depth_image_topic_name`:\
  `depth_image` モードで使用する深度画像（sensor_msgs/Image，`16UC1`・`32SC1` [mm] または `32FC1` [m]）です．\
  `info_topic_name` には同じ画像のカメラ情報を指定してください．

- `img_topic_name`:\
  img_topic_nameはこの画像認識をしている画像のトピック名です．\
  具体的には，sensor_msgs/Image型のメッセージが飛んでいるトピック名を指定する．\
  画像と点群の関係を見るために参照している．

- `x_min`, `x_max`, `y_min`, `y_max`, `z_min`, `z_max`:\
  `base_frame_name` における有効な空間範囲をメートル単位で指定します（座標変換後に適用．例：`base_footprint` では x 前方，y 左，z 上）．範囲外の点（壁や床など）は無視されます．

- `cluster_tolerance`:\
  どの程度離れた点群までは同一の物体とみなすかのしきい値です．\
  BoundingBox内に点群を飛ばした場合に，対象物に点群があたり，しきい値いないにある点群を1物体とみなしクラス分けを行います．
  そのため，あまり大きくすると点群1つ1つの探索範囲が広がり処理が遅くなってしまいます．\
  クラスタリングはボクセル化後の点群で行うため，`voxel_leaf_size` の2倍未満の値は2倍に引き上げられます（小さいと物体が分断されるため）．

- `min_clusterSize`:\
  どの程度の数以下の点群の集まりは対象物の点群から棄却するかのしきい値です．\
  点群をクラス分けした際に，この数以下の点群数だったらノイズとみなし棄却します．\
  点数はボクセル化後（`voxel_leaf_size` の立方体ごとに1点）で数えるため，小さめにしてください（5 mm ボクセル100個は25 cm²の面）．

- `max_clusterSize`:\
  どの程度の数以上の点群の集まりは対象物の点群から棄却するかのしきい値です．\
  点群をクラス分けした際に，この数以上の点群数だったら全く別の対象物(物体だったら床の点群など)を捉えてしまったとみなし棄却します．

- `noise_point_cloud_range`:\
  対象の物体の点群からノイズ面を除去し，中心座標に近づけるため除去量です．\
  クラス分けした点群から物体を抽出した後，床や背後の壁，左右の壁などx,y,z方向に点群をこの値分，更にカットします．
  こうすることで，より物体の部分のみにかかる点群に絞ることができます．
  しかし値を大きくしすぎると，物体分の点群まで多く削いでしまうため注意が必用です．

- `enable_id`:\
  `true` にすると，TFフレーム名およびオブジェクトIDに検出インデックスを付与します（例: `mug_0`, `mug_1`）．\
  同一クラスの物体が複数存在する場合に有効です．\
  `false` の場合はクラス名のみを使用します（例: `mug`）．

- `enable_auto_rotation`:\
  `true` にすると，点群の重心とバウンディングボックスの各軸方向の広がりを比較し，物体の向きを自動推定してTFの回転に反映します．\
  X方向の広がりがZ方向より大きい場合はY軸方向に90°回転，Y方向の広がりがZ方向より大きい場合はX軸に-90°・Y軸に90°回転します．\
  `false` の場合は回転なし（identity）となります．

- `qos_overrides` (サブスクライバのQoS):\
  検出結果（BBox・マスク・キーポイント）は reliable・depth 10，点群・深度画像・camera info は best effort で購読します．\
  ROS 2 標準の QoS override で，完全なトピック名ごとに変更できます（例: best effort で配信する検出器の場合）．
  ```yaml
  qos_overrides:
    /sam3_ros/object_masks:
      subscription:
        reliability: best_effort
  ```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


## 参考文献

* [ROS Jazzy](https://docs.ros.org/en/jazzy/index.html)
* [Point Cloud Library (PCL)](https://pointclouds.org/)
* [Perception PCL](https://github.com/ros-perception/perception_pcl)

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>



<!-- MARKDOWN LINKS & IMAGES -->
<!-- https://www.markdownguide.org/basic-syntax/#reference-style-links -->
[contributors-shield]: https://img.shields.io/github/contributors/TeamSOBITS/image_to_position.svg?style=for-the-badge
[contributors-url]: https://github.com/TeamSOBITS/image_to_position/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/TeamSOBITS/image_to_position.svg?style=for-the-badge
[forks-url]: https://github.com/TeamSOBITS/image_to_position/network/members
[stars-shield]: https://img.shields.io/github/stars/TeamSOBITS/image_to_position.svg?style=for-the-badge
[stars-url]: https://github.com/TeamSOBITS/image_to_position/stargazers
[issues-shield]: https://img.shields.io/github/issues/TeamSOBITS/image_to_position.svg?style=for-the-badge
[issues-url]: https://github.com/TeamSOBITS/image_to_position/issues
[license-shield]: https://img.shields.io/github/license/TeamSOBITS/image_to_position.svg?style=for-the-badge
[license-url]: LICENSE
