// Package follow 是行人跟随的库：选框、油门和转向、俯仰距离核对、YOLO 解码、
// 串口节拍和组帧。笔记本用 go test 测这个包，不链接 OpenCV，也不链接 ONNX Runtime。
//
// 部署是三条线，不要混在一个 package main 里：
//
//	vision/follow              本包。控制律和协议组帧，树莓派和测试都引用它
//	vision/follow/cmd/follow   树莓派进程。OpenCV 采集，ONNX Runtime 推理，再调用本包
//	firmware/app/follow            STM32 差速固件。TinyGo 入口，和 akeman 一样必须是 package main
//
// 带 //go:build ort 的文件才碰摄像头和推理，只在树莓派进程编译时进来。
// host 只放上位机，检测和控制律不进 host。
package follow
