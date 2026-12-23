# 钢球检测模型

**视觉作者**　[Jerryfish6567](https://github.com/Jerryfish6567) · [原仓库](https://github.com/Jerryfish6567/26-H-) · [本版模型包 yolo11.7z](https://github.com/Jerryfish6567/26-H-/blob/ac1aa3eff5131d7a15ca6f9c9e445fb0ce8fe411/yolo11.7z)

[newbee.mud](newbee.mud) 与 [newbee.cvimodel](newbee.cvimodel) 来自原包的 `yolo11_newbee/`，分别为 YOLO11 模型描述和编译后权重。输入为 320 × 224 RGB，类别为 `ball`。请将两者一起放到相机的 `/root/models/ball/`，无需保留压缩包的顶层目录。详见[相机使用说明](../../README.md)。

原包 SHA-256 为 `144b3236dc7e171c0ec9a4c532e8dda0d9ce6adb730b8d964cef9c77dbee837a`。[离线验证](../../../docs/validation.md)会核对仓库内两个部署文件的 [SHA-256](SHA256SUMS)。

视觉源码的 MIT 授权和设计文档的 CC BY 4.0 授权均不涵盖模型。原仓库和模型包中未见权重、训练数据或转换前模型的单独许可记录。再次分发或用于其他项目之前，请向模型权利人核实适用条款。

本项目没有提供训练集及训练流水线。如使用自己的权重，请同时更换描述文件，检查模型类别、输入尺寸与输出格式，重新标定像素到毫米的换算，并用静止球验证坐标方向。
