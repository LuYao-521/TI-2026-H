"""钢珠圆心定位、数轴位置估计和结果绘制。

本模块把原 BallCircleDetector 的职责拆成三个层次：
1. CircleLocator：只负责从 YOLO ROI 中寻找稳定的圆心。
2. AxisPositionEstimator：只负责像素坐标标定、滤波和零点滞回。
3. measure_ball_position：编排一次测量，并负责显示球心标记。
"""

from maix import image


# 霍夫圆参数。现场调试时优先调整 CIRCLE_THRESHOLD。
CIRCLE_THRESHOLD = 1000
# YOLO 框向四周扩展 40%，提高框偏小或目标靠近框边缘时的圆检出率。
ROI_MARGIN_RATIO = 0.40
MIN_RADIUS_RATIO = 0.15
MAX_RADIUS_RATIO = 0.75
# 与扩大后的 ROI 配套，允许圆心偏离 YOLO 框中心更远。
CIRCLE_CENTER_GATE_RATIO = 0.80
CIRCLE_FUSION_RADIUS = 3.0
# 快速运动时允许更大的跨帧位移。
CENTER_MAX_JUMP_PIXELS = 12.0
CENTER_MAX_JUMP_RATIO = 0.80

# 降低旧圆心在候选评分中的权重，避免真实高速目标因远离旧位置而被压制。
LAST_CENTER_SCORE_WEIGHT = 0.10

# 最多保持两帧最后一次有效结果，用于跨过短暂的运动模糊或单帧漏检。
MAX_LOST_FRAMES = 2

# 本机屏幕上的球心标记尺寸。
CENTER_POINT_RADIUS = 5

# 一维数轴标定参数。
# 像素 (170, 125) 为数轴零点；当前算法只使用 x 坐标。
AXIS_ORIGIN_PIXEL_X = 170.0
AXIS_ORIGIN_PIXEL_Y = 125.0
AXIS_PIXELS_PER_REFERENCE = 15.0
AXIS_POSITIVE_REFERENCE = 10.0
AXIS_UNITS_PER_PIXEL = (
    AXIS_POSITIVE_REFERENCE
    / AXIS_PIXELS_PER_REFERENCE
)
# 30 FPS 左右时使用 3 帧中值滤波，把群延迟控制在约一帧。
AXIS_FILTER_WINDOW = 3
AXIS_ZERO_ENTER_THRESHOLD = 1.0
AXIS_ZERO_EXIT_THRESHOLD = 2.0
# 正式控制默认关闭逐帧控制台输出，避免阻塞导致视觉周期抖动。
PRINT_AXIS_POSITION = False


def pixel_x_to_axis(pixel_x):
    """把图像横坐标线性换算成带正负号的一维数轴坐标。

    参数：
        pixel_x: 整幅图像坐标系中的横坐标，可以是亚像素浮点数。

    返回：
        尚未取整和滤波的数轴坐标。
    """
    return (pixel_x - AXIS_ORIGIN_PIXEL_X) * AXIS_UNITS_PER_PIXEL


def axis_to_pixel_x(axis_value):
    """把一维数轴坐标反向换算为整幅图像中的横坐标。

    该函数主要用于后续绘制刻度或检查标定结果，当前主循环暂未调用。
    """
    return int(
        round(
            AXIS_ORIGIN_PIXEL_X
            + axis_value / AXIS_UNITS_PER_PIXEL
        )
    )


class CircleLocator:
    """在 YOLO 检测框附近寻找钢珠圆心，不处理坐标滤波和显示。"""

    def __init__(self):
        """创建圆心定位器，并保存上一帧圆心用于抑制突跳。"""
        self.last_center = None
        self.lost_frames = 0

    @staticmethod
    def _expand_roi(img, roi):
        """向四周扩展 YOLO 检测框，并把范围裁剪在图像边界内。

        扩展 ROI 可以容忍 YOLO 框略小或略偏，但不会改变返回圆心所使用的
        整幅图像坐标系。
        """
        x, y, w, h = roi
        margin = max(3, int(min(w, h) * ROI_MARGIN_RATIO))
        x = max(0, x - margin)
        y = max(0, y - margin)
        w = min(img.width() - x, w + margin * 2)
        h = min(img.height() - y, h + margin * 2)
        return [x, y, w, h]

    def _candidate_score(self, circle, expected_x, expected_y):
        """计算候选圆代价，分数越小越可能是当前钢珠。

        评分综合 YOLO 框中心距离、上一帧圆心距离和霍夫圆强度。上一帧
        位置只用于轻量约束，避免背景圆或局部反光导致圆心突然跳变。
        """
        score = (
            (circle.x() - expected_x) ** 2
            + (circle.y() - expected_y) ** 2
        )
        if self.last_center is not None:
            score += LAST_CENTER_SCORE_WEIGHT * (
                (circle.x() - self.last_center[0]) ** 2
                + (circle.y() - self.last_center[1]) ** 2
            )
        strength = min(
            circle.magnitude() / float(CIRCLE_THRESHOLD),
            5.0,
        )
        return score - strength * 2.0

    @staticmethod
    def _fuse_nearby_circles(candidates, seed):
        """融合主候选附近的霍夫圆，得到更稳定的亚像素圆心。

        使用霍夫强度作为权重，同时对 x、y 和半径求加权平均。正常情况下
        seed 本身一定属于融合集合，因此权重和不会为零。
        """
        fusion_radius_sq = CIRCLE_FUSION_RADIUS * CIRCLE_FUSION_RADIUS
        neighbors = [
            circle
            for circle in candidates
            if (
                (circle.x() - seed.x()) ** 2
                + (circle.y() - seed.y()) ** 2
            ) <= fusion_radius_sq
        ]
        weights = [max(1, circle.magnitude()) for circle in neighbors]
        weight_sum = float(sum(weights))
        center_x = sum(
            circle.x() * weight
            for circle, weight in zip(neighbors, weights)
        ) / weight_sum
        center_y = sum(
            circle.y() * weight
            for circle, weight in zip(neighbors, weights)
        ) / weight_sum
        radius = sum(
            circle.r() * weight
            for circle, weight in zip(neighbors, weights)
        ) / weight_sum
        return center_x, center_y, radius

    def locate(self, img, roi):
        """在 YOLO ROI 内精定位圆心。

        参数：
            img: Maix 图像对象。
            roi: YOLO 检测框 [x, y, w, h]，使用整幅图像坐标。

        返回：
            成功时返回 (center_x, center_y, radius)，坐标可能包含小数；
            ROI 无效、没有找到合适圆或圆心突跳时返回 None。
        """
        if roi is None or len(roi) != 4:
            return None

        box_x, box_y, box_w, box_h = roi
        size = min(box_w, box_h)
        if size < 4:
            return None

        search_roi = self._expand_roi(img, roi)
        search_x, search_y, search_w, search_h = search_roi
        expected_x = box_x + box_w * 0.5
        expected_y = box_y + box_h * 0.5
        r_min = max(2, int(size * MIN_RADIUS_RATIO))
        r_max = max(r_min + 2, int(size * MAX_RADIUS_RATIO))

        circles = img.find_circles(
            roi=search_roi,
            x_stride=1,
            y_stride=1,
            threshold=CIRCLE_THRESHOLD,
            x_margin=5,
            y_margin=5,
            r_margin=5,
            r_min=r_min,
            r_max=r_max,
            r_step=1,
        )
        if not circles:
            return None

        center_gate = max(4.0, size * CIRCLE_CENTER_GATE_RATIO)
        center_gate_sq = center_gate * center_gate
        candidates = [
            circle
            for circle in circles
            if (
                search_x <= circle.x() <= search_x + search_w
                and search_y <= circle.y() <= search_y + search_h
                and (
                    (circle.x() - expected_x) ** 2
                    + (circle.y() - expected_y) ** 2
                ) <= center_gate_sq
            )
        ]
        if not candidates:
            return None

        seed = min(
            candidates,
            key=lambda circle: self._candidate_score(
                circle,
                expected_x,
                expected_y,
            ),
        )
        center_x, center_y, radius = self._fuse_nearby_circles(
            candidates,
            seed,
        )

        if self.last_center is not None:
            last_x, last_y = self.last_center
            last_still_in_box = (
                search_x <= last_x <= search_x + search_w
                and search_y <= last_y <= search_y + search_h
            )
            jump_sq = (
                (center_x - last_x) ** 2
                + (center_y - last_y) ** 2
            )
            max_jump = max(
                CENTER_MAX_JUMP_PIXELS,
                size * CENTER_MAX_JUMP_RATIO,
            )
            if last_still_in_box and jump_sq > max_jump * max_jump:
                return None

        self.last_center = (center_x, center_y)
        self.lost_frames = 0
        return center_x, center_y, radius

    def hold_last_center(self):
        """在短时漏检期间返回最后一次有效圆心。

        每调用一次代表完整的一帧没有得到有效圆心。最多保持
        MAX_LOST_FRAMES 帧；超过上限后清除旧状态并返回 None。
        """
        if self.last_center is None:
            return None

        self.lost_frames += 1
        if self.lost_frames > MAX_LOST_FRAMES:
            self.reset()
            return None
        return self.last_center

    def reset(self):
        """清除跨帧圆心状态，供目标切换或长时间丢失后重新定位。"""
        self.last_center = None
        self.lost_frames = 0


class AxisPositionEstimator:
    """把圆心横坐标转换成经过中值滤波和零点滞回的位置。"""

    def __init__(self):
        """创建空的滤波窗口，并从零点状态开始工作。"""
        self.history = []
        self.is_zero = True
        self.last_position = None

    @staticmethod
    def _median(values):
        """计算当前窗口的中位数，偶数个样本时取中间两项平均值。"""
        ordered_values = sorted(values)
        middle = len(ordered_values) // 2
        if len(ordered_values) % 2:
            return ordered_values[middle]
        return (
            ordered_values[middle - 1]
            + ordered_values[middle]
        ) * 0.5

    def update(self, pixel_x):
        """输入一次有效圆心横坐标，并返回最终整数数轴位置。

        处理顺序为：像素标定、固定窗口中值滤波、零点滞回、四舍五入。
        进入零点和离开零点采用不同阈值，可以减少零点附近来回跳变。
        """
        raw_position = pixel_x_to_axis(pixel_x)
        self.history.append(raw_position)
        if len(self.history) > AXIS_FILTER_WINDOW:
            self.history.pop(0)

        axis_position = self._median(self.history)
        if self.is_zero:
            if abs(axis_position) < AXIS_ZERO_EXIT_THRESHOLD:
                axis_position = 0.0
            else:
                self.is_zero = False
        elif abs(axis_position) <= AXIS_ZERO_ENTER_THRESHOLD:
            self.is_zero = True
            axis_position = 0.0

        self.last_position = int(round(axis_position))
        return self.last_position

    def reset(self):
        """清空历史样本和零点状态，使后续测量不受旧目标影响。"""
        self.history = []
        self.is_zero = True
        self.last_position = None


def draw_center_marker(img, center_x, center_y):
    """在本机显示图像上绘制白色外圈和红色球心点。

    RTSP 使用独立摄像头通道，因此该标记只影响传给本机屏幕的 AI 图像。
    """
    draw_x = int(round(center_x))
    draw_y = int(round(center_y))
    img.draw_circle(
        draw_x,
        draw_y,
        CENTER_POINT_RADIUS + 2,
        color=image.COLOR_WHITE,
        thickness=-1,
    )
    img.draw_circle(
        draw_x,
        draw_y,
        CENTER_POINT_RADIUS,
        color=image.COLOR_RED,
        thickness=-1,
    )


def measure_ball_position(img, roi, locator, estimator):
    """完成一次“圆心定位—坐标估计—结果绘制”流程。

    返回：
        成功时返回最终整数数轴位置；定位失败时返回 None。该函数保留原程序
        的控制台位置输出行为，但具体算法分别由 locator 和 estimator 完成。
    """
    result = locator.locate(img, roi)
    if result is None:
        return None

    center_x, center_y, _radius = result
    draw_center_marker(img, center_x, center_y)
    axis_measurement = estimator.update(center_x)

    if PRINT_AXIS_POSITION:
        position_text = (
            f"{axis_measurement:+d}"
            if axis_measurement != 0
            else "0"
        )
        print(f"[AXIS] position={position_text}")
    return axis_measurement


def hold_last_ball_position(img, locator, estimator):
    """在短时漏检期间保持最后一次球心标记和数轴位置。

    此函数每个完整视频帧最多调用一次。保持期内不向滤波器添加重复样本，
    只重画上一次有效球心并返回上一次位置；超过保持帧数后同时清空圆心和
    坐标滤波状态，防止目标重新出现时受到旧数据影响。
    """
    center = locator.hold_last_center()
    if center is None:
        estimator.reset()
        return None
    if estimator.last_position is None:
        return None

    draw_center_marker(img, center[0], center[1])
    return estimator.last_position
