# MaixCAM2 采集、分割与验收

以下命令从仓库的 `maixcam2/` 目录运行。板端使用带摄像头驱动的 MaixPy 镜像，工作站执行颜色工具需要 NumPy、OpenCV。第一次通电可先完成颜色检查和采集，训练权重和串口连接均可稍后准备。板端的 `capture`、`observe` 只使用相机。[MaixPy 摄像头](https://wiki.sipeed.com/maixpy/doc/en/vision/camera.html) · [MaixPy 的 OpenCV](https://wiki.sipeed.com/maixpy/doc/en/vision/opencv.html)

## 第一次使用真实镜头

1. 按最终比赛的高度、俯角、焦距装好相机，固定支架。画面中保留能看见推口外沿的近地面和中央摆阵的远端，检查车体是否遮住目标的接地边。记录镜头、分辨率、曝光、增益和白平衡。分辨率默认 `384×288`。换镜头、改变俯角、镜像或裁剪后，重新采集地面标定点。
2. 固定场景，放一个绿块和一块白纸，等曝光稳定。分别观察亮处、暗处、反光地面和队色边界。板端运行下例，每段写入新目录。目录中的 `images/` 是相机原图，`labels/` 用于人工标注，`frames.jsonl` 将图片和该设备的单调时钟配对。

   ```sh
   python3 -m rescue_vision capture config/bench.json sessions/day1-green --count 100 --interval-ms 250 --display
   ```

3. 把一次拍摄中的数张原图传到工作站，选物块内部的一小块均匀区域，记录左上角和宽高，单位都是原图像素。以下 `(113,95,8,8)` 为示意位置。只有同一物块在每张图的该位置都覆盖整个 ROI，才可共用一个 ROI。不同位置分别采样，再用留出场次检验阈值，保存经确认的结果。

   ```sh
   python3 -m rescue_vision.colour sample --label green --roi 113 95 8 8 sessions/day1-green/images/00000001.jpg > green.json
   ```

4. 把所选材料 `green`、`core`、`injured`、`hazard` 的采样结果合并成一个 `thresholds.json` 映射。只有 `green` 时可直接使用 `green.json`。保存的数组顺序为 `[Lmin,Lmax,amin,amax,bmin,bmax]`，L 范围为 0–100，a、b 为 −128–127。采样使用每通道 3% 与 97% 分位数并扩展余量；离线复测与板端实际分割共用同一段 RGB→OpenCV LAB 代码。

   ```sh
   python3 -m rescue_vision.colour preview --thresholds green.json --output review-green sessions/day1-green/images/*.jpg
   ```

5. 逐张核对 `*-green.png` 中白色像素是否覆盖可见物块直到接地线；并排看 `*-overlay.png` 与原图，检查绿色地贴、队服反光、推口、黑影、浅蓝队区误报。把验证过的映射写入板端配置的 `vision.lab_thresholds`，在车上用下面的命令复看。彩色轮廓附有类别，浅蓝线是物体下部的可见轮廓。板端 `observe` 将同帧结果写入 `frames.jsonl`。工作站 `colour preview` 的 `scenes.jsonl` 是离线逐帧记录，保存图像没有板端曝光时刻，时间戳为 0。

   ```sh
   python3 -m rescue_vision observe config/bench.json runs/bench-colour-01 --count 100 --save-overlays --display
   ```

`vision.exposure_us`、`vision.gain` 和 `vision.wb_gains` 可选。使用固定参数时，在比赛照明下实测清晰度、饱和与颜色分布，保存同一套参数用于采集和推理。白平衡四通道次序为 R、Gr、Gb、B。移动中用短曝光再检查轮廓拖影。相机采用单缓冲，拍摄时间取读取前的单调时刻，再减实测 `camera_lag_ms`。用同步亮灯和相机预览对照拍摄测量输入滞后，分开记录推理至控制的耗时。实际场景的帧龄会影响底盘是否接受观察。[MaixPy Camera API](https://wiki.sipeed.com/maixpy/api/maix/camera.html)

## 用手工真值复核颜色分割

选一整段未参与选阈值的场次，每种颜色另画独立的二值真值图。白色 `255` 表示该类所有可见像素，黑色 `0` 表示背景，保存为同尺寸的单通道 8 位 PNG。真值目录使用与 `preview` 预测相同的文件名，例如 `0000-00000001-green.png`。确认没有目标的图也提供全黑文件，避免把漏标当作准确负样本。不要从预测掩膜复制制成真值。

```sh
python3 -m rescue_vision.colour evaluate --predictions review-green --truth hand-labels --labels green
```

输出按类汇总前景像素的 IoU、精确率、召回率，并列出有物无人识别和空场误报的帧名；没有对应分母的指标显示 `null`。这个统计以像素为单位，另需人工逐实例检查并排的两个物体是否粘成一个，以及危险品被漏成可通行地面的帧数。保留不同光照场次各自的结果。

## 实例模型标签

原图按一帧一个同名 YOLO 分割 `.txt` 标注，每个独立实例一行 `class_id u1 v1 u2 v2 ...`，坐标除以原图宽高归一化。沿可见边缘走点，保留凹口、地面接触边和区域边界。人工无法辨清的极端遮挡场景单独保留供验收。类别顺序固定如下。

| ID | 类别 | 标注对象与易混场景 |
|---|---|---|
| 0 | `green` | 绿色普通物资，单独标每个立方体，覆盖远处小目标和相邻堆放。 |
| 1 | `core` | 黑色核心物资，沿可见正四面体边界。黑影、车轮另作反例。 |
| 2 | `injured` | 橙色长方体伤员，覆盖长边、短边、斜放和局部遮挡。 |
| 3 | `hazard` | 浅蓝危险品，特别采集蓝色队区、青色反光和被物块挡住的例子。 |
| 4 / 5 | `red_supply` / `red_medical` | 红方物资区、医疗区，按实际区域标出可见边界，拍到能分辨用途的全景和局部。 |
| 6 / 7 | `blue_supply` / `blue_medical` | 蓝方物资区、医疗区，同样按实际区域用途标注。 |
| 8 | `opponent` | 另一台机器人及其外伸机构，覆盖不同方位、速度和半入画。 |
| 9 | `free` | 确认裸露、可通行的地面。排除可见目标、车辆自身、遮挡、场外及不可通行区域。用简单多边形分片覆盖有孔的地面，分片不得跨越障碍物。 |

`unknown` 是运行时不确定观察的标签。工作区投影使用实际轮廓。地面标注多边形里的空洞不能靠单圈 YOLO 标签表达，训练时应分片。类别和目标实物以仓库赛项规则为准。[赛项规则](https://github.com/AUST-A310/EPIAC_rescue/blob/main/docs/competition/rules.md) · [Ultralytics 实例分割数据格式](https://docs.ultralytics.com/datasets/segment/)

每个场次保留独立目录，整个场次只进入 train、val、test 的其中一组。留出另一天或另一侧场地，避免相邻视频帧泄漏。分别覆盖两队阵营、启动与稳定曝光、远近目标、推口遮挡、空场、危险品贴邻绿块、物体恰好压线和区内有障碍物。记录各类实例数和尺寸，低召回的稀有类优先补拍对应场景。量化校准使用训练组有代表性的原图，最终测试组独立保留。

## 训练、导出和部署

这台 Apple Silicon Mac 使用 Python 3.12 原生训练，AX620E 编译使用同机的 Lima 虚拟机与官方 Pulsar2 6.0 镜像。工具存放在当前用户的应用支持目录。新 Mac 可执行 `python3.12 training/setup_mac.py`。首次需要联网下载约 5.48 GB 的 AX 官方文件及 Ubuntu 镜像，Lima 为这一个项目保留 6 GiB 内存和最高 40 GiB 的稀疏虚拟磁盘。退出使用后可通过下面的停止命令释放内存。[官方镜像](https://huggingface.co/AXERA-TECH/Pulsar2/tree/main/6.0) · [Lima Rosetta](https://lima-vm.io/docs/config/multi-arch/)

```sh
tools="$HOME/Library/Application Support/EPIAC-rescue"
py="$tools/train-venv/bin/python"
export LIMA_HOME="$HOME/.epi-rescue-lima"
"$tools/lima-2.3/bin/limactl" start --tty=false epi-rescue
"$py" training/mac_pipeline.py doctor
```

把不同拍摄场次分别放入 `sessions/<场次>/images/` 和同名 `labels/`。用 `split.json` 列出各自归属，例如 `{"train":["day1-green","day1-full"],"val":["day2-red"],"test":["day3-blue"]}`。默认采集、训练、导出使用 384×288。准备程序逐图解码，拒绝其他尺寸、未展开的 EXIF 旋转以及跨组重复图；`split-report.json` 保存场次、文件和 SHA-256。每个分组保留至少一个独立场次。INT8 标定需要至少 20 张训练组原图。

```sh
"$py" training/dataset.py sessions split.json prepared-dataset
"$py" training/mac_pipeline.py all prepared-dataset/dataset.yaml runs/rescue-01 --epochs 100 --batch 4
```

`all` 从 YOLO11n-seg 随机权重开始训练，并导出五输出 ONNX、校验 PyTorch 和 ONNX Runtime 的张量差异、依次编译 NPU2 和 NPU1，再校验 MUD 与两个芯片模型。默认使用 CPU，可选 `--device mps`。使用 `rect=True`、`overlap_mask=False`、禁用左右翻转和色调旋转，以保留成像方位、色相与区内物体的嵌套掩膜。分开执行或恢复已有权重时可用下列命令，输出位置均选新目录。

```sh
"$py" training/mac_pipeline.py train prepared-dataset/dataset.yaml runs/rescue-02 --epochs 100
"$py" training/mac_pipeline.py export runs/rescue-02/weights/best.pt prepared-dataset/images/train ax-job
"$py" training/mac_pipeline.py compile ax-job
"$tools/lima-2.3/bin/limactl" stop epi-rescue
```

`all` 的板端部署目录为 `runs/rescue-01/ax-job/deploy/`。将其中三个文件一起复制到 MaixCAM2 的 `maixcam2/models/`，配置 `vision.model="../models/rescue.mud"`、`vision.backend="yolo11_seg"`。先运行 `observe`，用叠加图核对推口、区边和接地边。[MaixCAM2 官方 AX620E 编译说明](https://wiki.sipeed.com/maixpy/doc/en/ai_model_converter/maixcam2.html)

对照 `ax-job/outputs.json` 检查导出张量。仓库适配 MaixCDK 的三尺度原始检测头模式，10 类、384×288 像素时 ONNX 输出如下；输入先高后宽。

| 名称 | ONNX 张量形状 | 转换至 AX 的排列 |
|---|---|---|
| `stride8` | `[1,74,36,48]` | NHWC |
| `stride16` | `[1,74,18,24]` | NHWC |
| `stride32` | `[1,74,9,12]` | NHWC |
| `prototype` | `[1,32,72,96]` | NHWC |
| `coefficients` | `[1,32,2268]` | `[1,2268,32]` |

`74 = 4×16 + 10`，`2268 = 36×48 + 18×24 + 9×12`。导出脚本核对训练模型的五张量与 ONNX Runtime 数值结果；真实 INT8 精度需要在板上再次评估。MUD 明确 `type=axmodel`、`model_type=yolo11`、`type=seg`、`input_type=rgb`，写入按训练次序排列的十个标签，同时指向 NPU2 与 NPU1 两个编译产物。`.pt`、普通 Detect 导出和将 Detection MUD 改个后缀都不能提供这五个分割张量。[MaixCDK YOLO11 后处理](https://github.com/sipeed/MaixCDK/blob/main/components/nn/include/maix_nn_yolo11.hpp)

## 在 MaixCAM2 上用同一批留出图验证 INT8

把原始分辨率的测试场次照片复制到板上，使用已编译的比赛模型配置。以下命令仅读取照片和 NPU，输出每帧十类原始模型二值掩膜、过滤后的实例叠加图及离线 `scenes.jsonl`。每类 PNG 是所有同类实例的像素并集，零检出时生成全黑掩膜。使用模型中的输入色序读取图片，绝不隐式拉伸。[MaixPy 图像文件加载](https://wiki.sipeed.com/maixpy/api/maix/image.html)

```sh
python3 -m rescue_vision.offline config/match.template.json review-ax-test sessions/day3-blue/images/*.jpg
python3 -m rescue_vision.colour evaluate --predictions review-ax-test --truth hand-labels-day3 --labels green core injured hazard opponent free
```

同一套手工真值可分别评估 LAB 和 AX，输入文件顺序需一致。像素精确率适合找误分区域，贴在一起的两个同类物块仍要按 `scenes.jsonl` 的实例数和接地线单独核对。PNG 表示后处理阈值及 NMS 后的真实 NPU 像素；`precise`、接地轮廓和额外 LAB 危险提示位于 JSON 中。离线场景的采集时刻是 0。

## 用同一批原图对照 PT、AX 与 CPU

`rescue_vision.offline` 同时保存每个独立实例的局部 mask 和 `instances.jsonl`，其中包含场次、来源图片 SHA-256、类、分数及原图矩形。一次传入完整测试组可避免漏帧。举例将整个 `prepared-dataset/images/test/` 复制到板上并保留其场次子目录。下例的通配符适用于 JPG 图片，混合格式时把各扩展名对应的文件都传入。

```sh
python3 -m rescue_vision.offline config/match.template.json review-int8 prepared-dataset/images/test/*/*.jpg
# 在 Mac 用从板上带回的 review-int8/ 执行
"$py" training/evaluate_instances.py prepared-dataset review-int8 --weights runs/rescue-01/weights/best.pt --conf 0.45 --iou 0.45 --output report-int8.json
```

报告按整场、各场次和各类列出 TP、FP、FN、精确率、召回率、已匹配实例的平均 mask IoU、预测粘连数和危险品像素被预测成通行地面的数量。同类按置信度从高到低与剩余真值逐一配对，默认 mask IoU 至少 0.5；某一预测覆盖两个真值各一半以上会计一次粘连。PT 的阈值用板端配置的 `conf/iou`。脚本核对完整测试清单和哈希，重排输入文件的顺序不影响配对。相邻帧、舵机动作或目标完全入区仍需按比赛过程另行验收。

导出时 `provenance.json` 保存源 PT 与 ONNX 文件的 SHA-256。双编译时先核对 ONNX，再将源指纹和两个 AX 文件的指纹写入 `rescue.mud`。离线推理核对实际文件，使用 `--weights` 配对时还会核对 PT 指纹。旧模型及旧记录可省略 `--weights` 独立评分。准备量化对照时，从要比较的 PT 重新导出和编译。全零掩膜的候选框按类计入 `empty_raw_masks`，与 Ultralytics 使用相同的有效实例口径。PT 接口已经丢弃空候选，报告中该计数为 `null`。车辆遇到这类空掩膜仍使用不确定观察处理。

只有 ONNX 时也能在 Mac 或带 OpenCV DNN 的 MaixCAM2 上复测同一套解码。把 `rescue.onnx`、`classes.json`、`outputs.json` 和导出时生成的 `provenance.json` 放在同一目录，创建例如 `config/onnx-observe.json`：

```json
{"vision":{"backend":"onnx_cpu","model":"../ax-job/rescue.onnx","width":384,"height":288,"conf":0.45,"iou":0.45}}
```

```sh
"$py" -m rescue_vision.offline config/onnx-observe.json review-cpu prepared-dataset/images/test/*/*.jpg
"$py" training/evaluate_instances.py prepared-dataset review-cpu --weights runs/rescue-02/weights/best.pt --conf 0.45 --iou 0.45 --output report-cpu.json
# 仅在 MaixCAM2 上调用真实相机，记录延时与安置效果
python3 -m rescue_vision observe config/onnx-observe.json runs/observe-cpu --count 30 --display
```

CPU 输入为 RGB、NCHW、FP32 除以 255，五输出转成与 NPU 相同的布局，之后共用解码、按类 NMS 和独立掩膜生成。板上需用原图确认其 OpenCV 镜像支持该网络，并记录实际帧龄。CPU 后端限定在观察和离线评估模式，`align`、`rehearse`、`match` 都由程序拒绝。

## 板端视觉向运动层提供的证据

- `open_perception(vision_config)` 打开摄像头和检测器，支持 `with` 关闭。`read_image()` 返回带序号、采集时刻和 Maix 图像的 `CapturedImage`，无图时返回 `None`；`rgb()` 取原分辨率 RGB，`save_jpeg(path)` 保存原图。
- `detect(captured)` 返回对应帧的 `Scene`。`read()` 合并采集与检测。板端使用 `nn.NN(...,dual_buff=False).forward_image()` 读取当帧五个张量。三个检测头做 DFL 解码并按类进行 NMS，因此区域和物块可以共存。每个实例都用自己的 32 个系数与只读原型单独相乘，将 logits 双线性上采样至原图再按该框裁切。`mask_threshold=127` 等价于 logits 大于零。板端确认输入尺寸、输出形状与浮点类型后才生成场景。官方封装的一个版本在重叠框内复用原型首通道作为累加区，本项目独立解码以保持实例之间的像素证据独立。[MaixPy 自定义后处理](https://wiki.sipeed.com/maixpy/doc/en/pro/customize_model.html) · [MaixCDK 分割实现](https://github.com/sipeed/MaixCDK/blob/main/components/nn/include/maix_nn_yolo11.hpp#L1417-L1442)
- `Detection.outline` 是原图像素中的实例外边界，区的凹角会保留。物块 `foot` 取该实例下部约 20% 的可见轮廓，作为接地位置证据；隐藏的背侧边和实际占地还需使用实物尺寸及地面标定。洞、触边、碎片、物块预测互相重叠等会降低可信度。精确凹多边形或全前景小格可证明局部地面可通行，孔和未观察区保留为未知。
- `vision.lab_thresholds` 在 NPU 模式下可为四种材料设置颜色复核。相应颜色的像素与实例重叠比例须达到 `min_lab_fraction`（默认 0.45），否则实例标记为 `precise=false`。显色且未获 NPU 解释的危险品色斑也作为不确定障碍上报。单独的 `lab` 模式输出颜色观察，可用于架空对中。颜色相同的物资区、医疗区以及另一台车，需要实例识别和场地语义共同判断。
- `paint_overlay(rgb,detections)` 返回独立的 RGB 叠加图。绿色外轮廓代表本次实例通过几何及已启用的颜色检查，橙色表示不确定，蓝色下缘是接地证据。`precise=true` 也不能替代实物尺寸、正确队区、退出后的多帧确认和赛场实测。

## Mac 工具链实测记录

2026-11-24 在 M3 MacBook Air 上用 20 张训练图、4 张验证图和 4 张测试图跑通了一整轮。三组分别来自不同的合成几何图案场次。随机初始化训练一个 epoch 得到 PT，复导出的 ONNX 与送入芯片编译器的文件逐字节一致。官方 Pulsar2 6.0（提交 `48520c11`）在本机 Lima/Rosetta 环境完成 NPU2 和 NPU1 编译，两份文件分别为 3,067,115 和 3,216,359 字节。两个已编译图均经解析确认，输入为 `uint8 [1,288,384,3]`，输出为上表所列的五个 float32 张量。两种模式均通过编译器指令级检查。

另将一张留出合成 RGB 图通过 `pulsar2 run` 输入已编译的 NPU2。取回五个输出，与相同输入的浮点 ONNX 逐张量比较，最低余弦相似度为 0.999968。同帧在置信度 0.35 下输出零个实例。队内实物识别、底盘联动和板上延时需用实际比赛模型和 MaixCAM2 分别验收。本地烟测样例的目录为 `~/Library/Application Support/EPIAC-rescue/verification/synthetic-seg-384x288/`，其中 `deploy/`、合成测试图、源权重指纹和编译日志仅供无动力加载核验。[AX620E 官方模拟器说明](https://pulsar2-docs.readthedocs.io/en/latest/user_guides_quick/quick_start_ax620e.html)

## 上车验收记录

按完整留出场次分别列出每类的实例召回、误报、掩膜 IoU、近/远件接地位置误差（毫米）。将每次漏掉危险品、错误识别己方区、空区被判畅通、压线件被误判完全入区的情况附上原始帧号。投影误差用场地上独立实测点验证，包含近端推口、远端摆阵和区域边角。将 PC 浮点和 MaixCAM2 INT8 的结果按同一组测试场景逐例检查，以板端结果作为速度和准确度依据。

最后在真实光照下重复空场、只见半个目标、两件贴邻、危险品挡路、遮住镜头、断开串口、推后反弹等场景。记录帧龄中位数、95 分位数和最大值，以及图像停滞后底盘停止的时间。只有物块全入己方正确区域且退出后仍存在才算一次完整转运。这里没有队内权重、真实标注、相机镜头延迟或板端实测成绩；这些结果留给装车验收填入。
