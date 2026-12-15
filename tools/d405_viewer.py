# -*- coding: utf-8 -*-
"""D405 实时深度图与三维点云可视化工具。

职责：
1. 使用 RealSense SDK 打开 D405 的深度流（仅启用深度流）。
2. 将深度图做伪彩色映射，并用 OpenCV 窗口实时显示。
3. 用 RealSense 点云工具生成顶点，抽样后在 Open3D 窗口实时显示。

本文件是独立工具脚本，不依赖也不修改 EGO-Planner 的原有源码，
不包含 ROS、飞控、定位、规划、录像、截图、文件保存、滤波等功能。
"""

import time

import cv2
import numpy as np
import open3d as o3d
import pyrealsense2 as rs

# 深度流与显示相关常量
WIDTH = 640          # 深度图宽度（像素）
HEIGHT = 480         # 深度图高度（像素）
FPS = 30             # 向相机请求的深度流帧率
POINT_STEP = 2       # 点云在行、列方向上的抽样步长（每隔 POINT_STEP 取一个点）
COLOR_MIN_M = 0.07   # 伪彩色映射的近端距离（米），仅用于颜色映射
COLOR_MAX_M = 0.50   # 伪彩色映射的远端距离（米），仅用于颜色映射


def create_pipeline():
    """创建并启动 D405 深度采集管线。

    输入：无（从系统枚举 RealSense 设备）。
    输出：(pipeline, depth_scale)
        pipeline    : 已启动的 rs.pipeline 对象，供主循环取帧。
        depth_scale : 每个原始深度单位对应的米数，单位 m / raw unit。

    异常：未找到名称包含 "D405" 的设备时抛出 RuntimeError。
    """
    ctx = rs.context()
    devices = ctx.query_devices()

    matched_device = None
    for dev in devices:
        # camera_info.name 形如 "Intel RealSense D405"
        name = dev.get_info(rs.camera_info.name)
        if "D405" in name:
            matched_device = dev
            break

    if matched_device is None:
        raise RuntimeError("未找到 D405 设备，请确认相机已正确连接。")

    serial_number = matched_device.get_info(rs.camera_info.serial_number)

    pipeline = rs.pipeline()
    config = rs.config()
    # 通过序列号指定匹配到的 D405 设备
    config.enable_device(serial_number)
    # 仅启用深度流，不启用彩色流、红外流或其他传感器
    config.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, FPS)

    profile = pipeline.start(config)
    # 从实际深度传感器读取 depth_scale：
    # 实际距离（米） = 原始深度值 * depth_scale
    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = depth_sensor.get_depth_scale()

    return pipeline, depth_scale


def create_depth_image(depth_raw, depth_scale):
    """把原始深度数组转换为以米为单位的深度图和伪彩色图。

    输入：
        depth_raw   : HEIGHT×WIDTH 的 uint16 数组，来自深度帧。
        depth_scale : 每个原始深度单位对应的米数（m / raw unit）。

    输出：(depth_m, depth_color)
        depth_m     : float32 数组，实际距离，单位米；
                      换算公式：depth_m = depth_raw * depth_scale。
        depth_color : HEIGHT×WIDTH×3 的 uint8 图像，OpenCV BGR 格式。

    伪彩色映射原理：
        先把 [COLOR_MIN_M, COLOR_MAX_M] 线性归一化到 0~1，
        裁剪后映射到 0~255 并转为 uint8；
        再用 (255 - 映射值) 做反向映射后送入 cv2.COLORMAP_JET，
        使得近处（小距离）落在 JET 红色端、远处（大距离）落在蓝色端；
        原始深度为 0 的像素表示无效，直接显示为黑色。
        注意：COLOR_MIN_M、COLOR_MAX_M 只影响颜色，不会删除范围外的有效点云。
    """
    depth_m = depth_raw.astype(np.float32) * depth_scale

    # 线性归一化到 0~1，并裁剪到 [0, 1]
    normalized = (depth_m - COLOR_MIN_M) / (COLOR_MAX_M - COLOR_MIN_M)
    # 映射到 0~255，裁剪至 0~255 后转为 uint8
    mapped = np.clip(normalized, 0.0, 1.0) * 255.0
    mapped = np.clip(mapped, 0, 255).astype(np.uint8)

    # 反向映射后使用 JET 伪彩色：近处红色，远处蓝色
    inverted = (255 - mapped).astype(np.uint8)
    depth_color = cv2.applyColorMap(inverted, cv2.COLORMAP_JET)

    # 原始深度为 0 的像素显示为黑色（BGR = (0, 0, 0)）
    invalid_mask = depth_raw == 0
    depth_color[invalid_mask] = (0, 0, 0)

    return depth_m, depth_color


def create_point_cloud(depth_frame, depth_color, rs_points):
    """根据深度帧生成抽样后的三维点云坐标与颜色。

    输入：
        depth_frame : RealSense 深度帧。
        depth_color : create_depth_image 得到的 BGR 伪彩色图。
        rs_points   : 主函数创建并重复使用的 rs.pointcloud() 对象。

    输出：(xyz, rgb)
        xyz : N×3 的 float32 数组，单位米，处于 RealSense 相机光学坐标系：
              X 向右，Y 向下，Z 向前。
        rgb : N×3 的 float32 数组，取值范围 0~1。

    单位说明：
        RealSense SDK 输出的三维顶点单位已经是米，因此不再乘 depth_scale。

    抽样与颜色对应关系：
        顶点整理为 HEIGHT×WIDTH×3 后，在行、列方向按 POINT_STEP 抽样；
        depth_color 使用完全相同的行列索引抽样，保证每个采样点的颜色一一对应；
        颜色从 BGR 转换为 RGB，转为浮点数并除以 255 归一化；
        坐标与颜色分别整理为 N×3 后使用同一个掩码，
        只保留坐标有限且 Z>0 的点。
    """
    points = rs_points.calculate(depth_frame)
    vertices = points.get_vertices()
    # 顶点为 float32，展平后整理为 HEIGHT×WIDTH×3
    vertices_raw = np.asanyarray(vertices).view(np.float32)
    vertices_grid = vertices_raw.reshape(HEIGHT, WIDTH, 3)

    # 在行、列方向按 POINT_STEP 抽样
    vertices_sampled = vertices_grid[::POINT_STEP, ::POINT_STEP]
    # 颜色使用与顶点相同的行列索引抽样，保持对应关系
    color_sampled = depth_color[::POINT_STEP, ::POINT_STEP]

    # BGR 转 RGB，转为浮点数并除以 255
    color_rgb = cv2.cvtColor(color_sampled, cv2.COLOR_BGR2RGB)
    color_rgb = color_rgb.astype(np.float32) / 255.0

    # 坐标与颜色分别整理为 N×3
    xyz = vertices_sampled.reshape(-1, 3).astype(np.float32)
    rgb = color_rgb.reshape(-1, 3).astype(np.float32)

    # 使用相同掩码保留坐标有限且 Z>0 的点
    valid_mask = np.isfinite(xyz).all(axis=1) & (xyz[:, 2] > 0)
    xyz = xyz[valid_mask]
    rgb = rgb[valid_mask]

    return xyz, rgb


def main():
    """主循环：同步实时显示 D405 深度伪彩色图与 Open3D 三维点云。

    输入：无。
    输出：无（实时显示窗口，按 Q / Esc 或关闭任一窗口退出）。
    """
    pipeline = None
    pipeline_started = False
    vis = None

    try:
        pipeline, depth_scale = create_pipeline()
        pipeline_started = True

        # 重复使用的点云计算对象与几何对象（不每帧新建）
        rs_points = rs.pointcloud()
        point_cloud = o3d.geometry.PointCloud()

        # 创建 OpenCV 深度图显示窗口
        cv2.namedWindow("D405 Depth", cv2.WINDOW_AUTOSIZE)

        # 创建 Open3D 点云窗口：800×600，深灰色背景，点大小 2.0
        vis = o3d.visualization.Visualizer()
        vis.create_window(window_name="D405 Point Cloud", width=800, height=600)
        render_option = vis.get_render_option()
        render_option.background_color = np.asarray([0.2, 0.2, 0.2])
        render_option.point_size = 2.0

        geometry_added = False   # 点云几何体是否已添加到窗口
        fps_value = 0.0          # 最近一次统计得到的实际显示帧率
        fps_frame_count = 0      # 当前统计区间内已显示的帧数
        fps_segment_start = time.perf_counter()  # 当前统计区间起始时刻

        while True:
            frames = pipeline.wait_for_frames()
            depth_frame = frames.get_depth_frame()
            if not depth_frame:
                continue

            # 使用 np.asanyarray() 获取原始深度数组（uint16）
            depth_raw = np.asanyarray(depth_frame.get_data())
            depth_m, depth_color = create_depth_image(depth_raw, depth_scale)
            xyz, rgb = create_point_cloud(depth_frame, depth_color, rs_points)

            # 将坐标与颜色分别赋给点云的 points 和 colors
            point_cloud.points = o3d.utility.Vector3dVector(xyz)
            point_cloud.colors = o3d.utility.Vector3dVector(rgb)

            if not geometry_added:
                # 首次获得非空点云：添加几何体并初始化视角
                if len(xyz) > 0:
                    vis.add_geometry(point_cloud)
                    view_control = vis.get_view_control()
                    view_control.set_front([0, 0, -1])
                    view_control.set_up([0, -1, 0])
                    view_control.set_lookat([0, 0, 0.3])
                    geometry_added = True
            else:
                # 后续帧只更新已有几何体：
                # 不重建窗口、不重复 add_geometry、不重置视角
                vis.update_geometry(point_cloud)

            # 处理 Open3D 窗口事件并刷新渲染；窗口被关闭时 poll_events() 返回 False
            if not vis.poll_events():
                break
            vis.update_renderer()

            # 在深度图副本上绘制中心十字标记与状态文字
            display = depth_color.copy()
            center_x = WIDTH // 2
            center_y = HEIGHT // 2
            cv2.drawMarker(display, (center_x, center_y), (255, 255, 255),
                           cv2.MARKER_CROSS, 16, 1)

            # 读取中心像素深度（单位米），乘以 1000 换算为毫米
            center_depth_m = float(depth_m[center_y, center_x])

            # 实际显示帧率计算：
            # 每经过至少 1 秒，用“该区间内已显示帧数 / 实际经过的秒数”更新一次，
            # 然后清零帧数并重新开始下一段统计。
            fps_frame_count += 1
            now = time.perf_counter()
            elapsed = now - fps_segment_start
            if elapsed >= 1.0:
                fps_value = fps_frame_count / elapsed
                fps_frame_count = 0
                fps_segment_start = now

            cv2.putText(display, f"FPS: {fps_value:.1f}", (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            if center_depth_m > 0.0:
                depth_text = f"Depth: {center_depth_m * 1000.0:.1f} mm"
            else:
                depth_text = "Depth: N/A"
            cv2.putText(display, depth_text, (10, 58),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            # 显示深度伪彩色图并处理 OpenCV 窗口事件
            cv2.imshow("D405 Depth", display)
            key = cv2.waitKey(1) & 0xFF
            # 按 Q / q 或 Esc 退出
            if key in (ord("q"), ord("Q"), 27):
                break
            # OpenCV 窗口被关闭时退出
            if cv2.getWindowProperty("D405 Depth", cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        # 释放已成功启动的相机
        if pipeline_started and pipeline is not None:
            pipeline.stop()
        # 释放已创建的 Open3D 窗口
        if vis is not None:
            vis.destroy_window()
        # 释放 OpenCV 窗口
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()