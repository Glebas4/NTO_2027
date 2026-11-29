from clover2 import Clover2
import cv2 as cv
import time
import rclpy
from rclpy.task import Future
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import threading
import numpy as np
from sensor_msgs.msg import CameraInfo
import math


gray_low = (0, 0, 100)
gray_up = (0, 0, 110)


drone = Clover2()
time.sleep(5)



def filt_rects(contours, min_area=80):
    # 1. Собираем все прямоугольники крупнее минимального шума
    rects = []
    for cnt in contours:
        if cv.contourArea(cnt) >= min_area:
            rects.append(cv.boundingRect(cnt))  # (x, y, w, h)

    # 2. Сортируем от самого большого к самому маленькому
    rects.sort(key=lambda r: r[2] * r[3], reverse=True)

    outer_rects = []
    for (x, y, w, h) in rects:
        cx = x + w / 2.0
        cy = y + h / 2.0

        # Проверяем, не лежит ли центр этого прямоугольника внутри уже принятого большого
        is_inside = False
        for (ox, oy, ow, oh) in outer_rects:
            # Небольшой запас в 5 пикселей по краям
            if (ox - 5) <= cx <= (ox + ow + 5) and (oy - 5) <= cy <= (oy + oh + 5):
                is_inside = True
                break

        if not is_inside:
            outer_rects.append((x, y, w, h))

    return outer_rects



def get_front_cam():
    global drone
    event = threading.Event()
    cam_params = None

    def callback(msg):
        nonlocal cam_params
        if not event.is_set():
            cam_params = {
                "width": msg.width,
                "height": msg.height,
                "fx": msg.k[0],
                "fy": msg.k[4],
                "cx": msg.k[2],
                "cy": msg.k[5],
            }
            event.set()

    node = drone if hasattr(drone, "create_subscription") else drone.node
    sub = node.create_subscription(CameraInfo, "/front_camera/camera/camera_info", callback, 1)

    event.wait(timeout=2.0)
    node.destroy_subscription(sub)
    return cam_params



def gen_leps_rects(img_bgr):
    h, _ = img_bgr.shape[:2]

    hsv = cv.cvtColor(img_bgr, cv.COLOR_BGR2HSV)
    lower_sky = np.array([100, 115, 250])
    upper_sky = np.array([115, 255, 255])
    sky_mask = cv.inRange(hsv, lower_sky, upper_sky)


    not_sky = cv.bitwise_not(sky_mask)


    gray = cv.cvtColor(img_bgr, cv.COLOR_BGR2GRAY)
    _, white_floor = cv.threshold(gray, 235, 255, cv.THRESH_BINARY)
    poles_and_wires = cv.bitwise_and(not_sky, cv.bitwise_not(white_floor))


    poles_and_wires[:int(h * 0.23), :] = 0


    sky_dilated = cv.dilate(sky_mask, np.ones((15, 15), np.uint8))


    vertical_kernel = cv.getStructuringElement(cv.MORPH_RECT, (1, 15))
    poles_only = cv.morphologyEx(poles_and_wires, cv.MORPH_OPEN, vertical_kernel)


    glue_kernel = cv.getStructuringElement(cv.MORPH_RECT, (9, 35))
    poles_solid = cv.morphologyEx(poles_only, cv.MORPH_CLOSE, glue_kernel)


    final_mask = np.zeros_like(poles_solid)
    contours, _ = cv.findContours(poles_solid, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)

    # Сначала отбираем только те контуры, которые касаются неба
    valid_contours = []
    for cnt in contours:
        obj_mask = np.zeros_like(poles_solid)
        cv.drawContours(obj_mask, [cnt], -1, 255, -1)
        if cv.countNonZero(cv.bitwise_and(obj_mask, sky_dilated)) > 0:
            cv.drawContours(final_mask, [cnt], -1, 255, -1)
            valid_contours.append(cnt)

    # Фильтруем прямоугольники уже только по валидным контурам
    rects = filt_rects(valid_contours)

    # Переводим маску в цветной формат BGR, чтобы нарисовать зелёные рамки и точки
    debug_img = cv.cvtColor(final_mask, cv.COLOR_GRAY2BGR)
    for (x, y, w, h) in rects:
        # Рисуем сам прямоугольник (зелёный)
        cv.rectangle(debug_img, (x, y), (x + w, y + h), (0, 255, 0), 2)
        # Рисуем красную точку в центре основания (u, v_bottom)
        u = int(x + w / 2)
        v_bottom = int(y + h)
        cv.circle(debug_img, (u, v_bottom), 4, (0, 0, 255), -1)

    cv.imwrite("mask.png", debug_img)

    return rects




def get_front_img():
    global drone
    bridge = CvBridge()
    event = threading.Event()
    result = {"img": None}

    def callback(msg):
        if not event.is_set():
            result["img"] = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            event.set()  # Сигнализируем, что кадр пойман

    # Создаём подписку прямо от ноды drone (если drone — обёртка, используйте drone.node)
    node = drone if hasattr(drone, "create_subscription") else drone.node
    sub = node.create_subscription(Image, "/front_camera/camera/image_raw", callback, 1)

    # Ждём прихода кадра, не запуская второй spin (так как Clover2 уже крутит его в фоне)
    event.wait(timeout=2.0)

    # Удаляем подписку сразу после получения кадра
    node.destroy_subscription(sub)
    return result["img"]


def lep_cords(u, v_bottom):
    global drone
    params = get_front_cam()
    fx = get_front_cam()['fx']
    fy = get_front_cam()['fy']
    cx = get_front_cam()['cx']
    cy = get_front_cam()['cy']

    # Смещение нижней точки опоры вниз от линии горизонта (в пикселях)
    dy_px = v_bottom - cy
    if dy_px <= 0:
        return None  # Точка выше горизонта, в пол не попадает

    t = drone.get_position()
    drone_x = t.x
    drone_y = t.y
    drone_z = t.z
    drone_yaw = t.yaw

    dist_forward = drone_z * (fy / dy_px)

    # 3. Боковое смещение влево/вправо от оси взгляда дрона
    dx_px = u - cx
    dist_side = -dist_forward * (dx_px / fx)  # Знак минус, так как в ROS ось Y направлена влево

    # 4. Переводим локальные (dist_forward, dist_side) в глобальные координаты карты (map)
    ground_x = drone_x + dist_forward * math.cos(drone_yaw) - dist_side * math.sin(drone_yaw)
    ground_y = drone_y + dist_forward * math.sin(drone_yaw) + dist_side * math.cos(drone_yaw)

    return round(ground_x, 3), round(ground_y, 3)



def find_lep_dist(rects):
    global drone
    #fy = get_front_cam()['fy']
    #hsv = cv.cvtColor(img, cv.COLOR_BGR2HSV)
    #bin_img = cv.inRange(hsv, gray_low, gray_up)

    #contours, _ = cv.findContours(bin_img, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)


    for rect in rects:
        x, y, w, h = rect
        u = x + w / 2.0 
        v_bottom = y + h

        print(lep_cords(u, v_bottom))

drone.navigate_wait(frame_id="base_link", z=0.89, speed=0.5)

path = [[0.0, 0.0, 45], [4.5, 0.0, 90], [9.0, 0.0, 135]]

for x, y, yaw in path:
    drone.navigate_wait(frame_id="map", x=x, y=y, z=0.89, speed=0.5, yaw=math.radians(yaw))
    time.sleep(2)
    frame = get_front_img()
    if frame is not None:
        cnts = gen_leps_rects(frame)
        find_lep_dist(cnts)

    else:
        print('None')
