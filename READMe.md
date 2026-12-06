# 作业概况

## 实现思路
从识别方法入手，先把识别的算法搭建出来，再逐步补充节点间的通信。 

### 识别方法
识别采用cv::aruco::detectMarkers函数，标出码值，然后用cv::aruco::estimatePoseBoard求出位姿。
用used_point记录参与计算的码的数量，并用来判断能否求出位姿。
计算出位姿会画出坐标轴，未计算出则显示红色stale以及stale时间，若第一帧没显示出来则显示-10086。
无论是否计算出都会画出检测到的码。

### 超时检测
每100ms检测一次，如果距离上一次传入图像的时间超过200ms，判断超时，发布一次观测状态

## 板坐标轴方向
X轴（红色）：平行于板子表面，从板子的左侧指向右侧
Y轴（绿色）：平行于板子表面，从板子的底部指向顶部
Z轴（蓝色）：垂直于板子表面，从板子正面直直地指向相机/观察者

## 编译与启动方法
编译
```bash
source colcon_build.sh
```
运行（video模式）
```bash
ros2 launch launch/main.launch.py source:=video \
  video_path:="$PWD/media/test.avi" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml"
```
运行（live模式）
```bash
ros2 launch launch/main.launch.py source:=live \
  camera_info_url:="file://$PWD/config/DA3113952.yaml"
```

## 测试结果
图片输出卡顿明显，但是不知道是电脑的原因还是代码的原因
中间的码存在漏检的问题
