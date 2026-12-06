import cv2 as cv
import numpy as np
from clover2 import Clover2
from clover2_fcu_bridge.navigation_task import NavigationAbortedError
import math
import time
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


mark_z = 0.3
#mark_z = 0.7
#mark_z = 0.5
min_area = 20


drone = Clover2()
time.sleep(1)


info = drone.camera().get_camera_info().k
fx = info[0]
fy = info[4]
cx = info[2]
cy = info[5]


found_leps = [(1.0, 1.0)]
nan = float('nan')

bridge = CvBridge()




def get_dist(pnt1: tuple, pnt2: tuple) -> float:
    x1, y1 = pnt1
    x2, y2 = pnt2
    return math.sqrt((x2-x1)**2 + (y2-y1)**2)




def filter_segments(binary_mask, min_area=55, min_length=75):
    num_labels, labels, stats, _ = cv.connectedComponentsWithStats(binary_mask, connectivity=4)

    mask = np.zeros_like(binary_mask)

    for i in range(1, num_labels):
        area = stats[i, cv.CC_STAT_AREA]
        w = stats[i, cv.CC_STAT_WIDTH]
        h = stats[i, cv.CC_STAT_HEIGHT]
        diag = np.hypot(w, h)

        if area >= min_area and diag >= min_length:
            mask[labels == i] = 255

    return mask




def clear_mask(clean_mask):
    num_labels, labels, _, _ = cv.connectedComponentsWithStats(clean_mask, connectivity=4)
    
    mask = np.zeros_like(clean_mask)
    segments = []

    for i in range(1, num_labels):
        ys, xs = np.where(labels == i)
        if len(xs) < 20:
            continue

        pts = np.column_stack((xs, ys)).astype(np.float32)


        vx, vy, x0, y0 = cv.fitLine(pts, cv.DIST_L2, 0, 0.01, 0.01)
        vx, vy, x0, y0 = float(vx), float(vy), float(x0), float(y0)


        projections = (xs - x0) * vx + (ys - y0) * vy
        t_min, t_max = np.min(projections), np.max(projections)

        x1, y1 = int(round(x0 + t_min * vx)), int(round(y0 + t_min * vy))
        x2, y2 = int(round(x0 + t_max * vx)), int(round(y0 + t_max * vy))

        segments.append((x1, y1, x2, y2))
        cv.line(mask, (x1, y1), (x2, y2), 255, 2)


    return clean_mask, segments




def get_vec(segments):
    if not segments:
        return None, None

    vectors = []
    for x1, y1, x2, y2 in segments:
        dx, dy = x2 - x1, y2 - y1


        if (-dx + dy) < 0:
            dx, dy = -dx, -dy

        length = math.hypot(dx, dy)
        if length > 0:
            vectors.append((dx / length, dy / length))

    if not vectors:
        return None, None

    mean_vx = float(np.mean([v[0] for v in vectors]))
    mean_vy = float(np.mean([v[1] for v in vectors]))

    norm = math.hypot(mean_vx, mean_vy)
    if norm == 0:
        return None, None

    vx, vy = mean_vx / norm, mean_vy / norm
    return round(vx, 2), round(vy, 2)




def follow_wire(img):
    hsv = cv.cvtColor(img, cv.COLOR_BGR2HSV)
    bin_img = cv.inRange(hsv, (0, 0, 75), (0, 255, 85))
#    bin_img[330:, 0:245] = 0

    bruh_mask = filter_segments(bin_img)
    _, segments = clear_mask(bruh_mask)

    vx, vy = get_vec(segments)

    if vx is not None:
        try:
            drone.navigate_wait(frame_id='base_link', x=vy, y=vx, z=0.0, yaw=nan, speed=1.0)
        except NavigationAbortedError:
            print('zalupa')
        return True

    return False




def find_lep(img_bgr, cam_pitch=0.0) -> tuple:
    t = drone.get_position()

    drone_x = t.x
    drone_y = t.y
    drone_z = t.z
    drone_roll = t.roll
    drone_pitch = t.pitch
    drone_yaw = t.yaw

    crop_left = 0
    crop_up = 0

    hsv = cv.cvtColor(img_bgr, cv.COLOR_BGR2HSV)
    lower_blue = np.array([110, 160, 240])
    upper_blue = np.array([127, 180, 255])
    mask = cv.inRange(hsv, lower_blue, upper_blue)

    contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    if not contours:
        return (None, None)

    largest = max(contours, key=cv.contourArea)
    if cv.contourArea(largest) < min_area:
        return (None, None)

    M = cv.moments(largest)
    if M["m00"] == 0:
        return (None, None)

    u = (M["m10"] / M["m00"]) + crop_left
    v = (M["m01"] / M["m00"]) + crop_up

    dz = drone_z - mark_z
    if dz <= 0.1:
        return (None, None)

    # 1. Луч в системе координат корпуса дрона без учёта наклона (с сохранением вашего разворота осей: верх = назад, влево = вправо)
    ray_cam = np.array([
        (v - cy) / fy,   # X (вперёд/назад)
        (u - cx) / fx,   # Y (влево/вправо)
        -1.0             # Z (вниз к земле)
    ])

    # 2. Поворачиваем луч на угол наклона камеры (cam_pitch вокруг оси Y)
    cp_c, sp_c = math.cos(cam_pitch), math.sin(cam_pitch)
    R_cam = np.array([
        [ cp_c, 0.0, sp_c],
        [  0.0, 1.0,  0.0],
        [-sp_c, 0.0, cp_c]
    ])
    ray_body = R_cam @ ray_cam

    # 3. Поворачиваем луч на текущие углы самого дрона (roll, pitch, yaw) в систему map
    cr, sr = math.cos(drone_roll), math.sin(drone_roll)
    cp, sp = math.cos(drone_pitch), math.sin(drone_pitch)
    cy_d, sy_d = math.cos(drone_yaw), math.sin(drone_yaw)

    R_x = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    R_y = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    R_z = np.array([[cy_d, -sy_d, 0.0], [sy_d, cy_d, 0.0], [0.0, 0.0, 1.0]])

    ray_map = (R_z @ R_y @ R_x) @ ray_body

    # 4. Находим пересечение луча с горизонтальной плоскостью Z = mark_z
    # Если ray_map[2] >= 0, луч смотрит выше горизонта и в пол не попадает
    if ray_map[2] >= -1e-6:
        return (None, None)

    scale = -dz / ray_map[2]
    map_x = drone_x + scale * ray_map[0]
    map_y = drone_y + scale * ray_map[1]

    return (round(float(map_x), 3), round(float(map_y), 3))




def calc_check_cords(leps_cords: list) -> tuple: #leps_cords: lep_3 -> lep_2 -> lep_1 тока такой порядок
    #res = []

    x3, y3 = leps_cords[0]
    x2, y2 = leps_cords[1]
    dx = abs(x3 - x2)
    dy = abs(y3 - y2)

    if dx != 0:
        ang = math.atan(dy/dx)
    else:
        ang = 1.57

    x_check = round(1.2 * math.cos(ang), 2)
    y_check = round(1.2 * math.sin(ang), 2)

    pnt1 = (round(x3-x_check, 2), round(y3-y_check, 2), round(ang, 2))
    #print('lep_3 ', x_check, y_check, math.degrees(ang))
    #res.append((round(x2-x_check, 2), round(y2-y_check, 2), round(ang, 2)))


    x1, y1 = leps_cords[2]
    dx = abs(x2 - x1)
    dy = abs(y2 - y1)

    if dx != 0:
        ang = round(math.atan(dy/dx), 2)
    else:
        ang = 1.57

    x_check = round(1.2 * math.cos(ang), 2)
    y_check = round(1.2 * math.sin(ang), 2)

    pnt2 = ((round(x2-x_check, 2), round(y2-y_check, 2), round(ang, 2)))
    pnt3 = (round(x1+x_check, 2), round(y1+y_check, 2), round(ang+3.14, 2))

    #print('lep_2 & lep_1', x_check, y_check, f'lep_2_yaw = {math.degrees(ang)}', f'lep_1_yaw = {math.degrees(ang-3.14)}')

    return pnt1, pnt2, pnt3




def sequence(leps_cords: list) -> list: #lep_3 -> lep_2 -> lep_1
    res = [None, None, None]

    #res[0] = leps_cords


    start = leps_cords[0]

    a = leps_cords[1]
    b = leps_cords[2]



    if get_dist(a[:2], start[:2]) > get_dist(b[:2], start[:2]):
        res[0] = a
        res[1] = b
    else:
        res[0] = b
        res[1] = a

    res[2] = start

    return res




def lep_callback(msg: Image) -> None:
    img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8") #[120:360, 200:440]
    if len(found_leps) < 3:
        point = find_lep(img)
        if point[0] is not None:
            is_new = True

            for cord in found_leps:
                if get_dist(point, cord) < 2:
                    is_new = False
                    break

            if is_new:
                found_leps.append(point)
                print(f'!lep found at {point}')




def find_isol_px(img_bgr, min_area=40):
    hsv = cv.cvtColor(img_bgr, cv.COLOR_BGR2HSV)

    color_ranges = {
        "red": [
            # Нижний ярко-красный изолятор (высокая насыщенность S > 150 и яркость V > 180)
            (np.array([0, 140, 180]), np.array([180, 255, 255])),
            (np.array([170, 140, 180]), np.array([180, 255, 255])),
        ],
        "brown": [
            # Верхний приглушённый коричневый изолятор (умеренная насыщенность S: 50..145 и более низкая яркость V: 60..175)
            (np.array([0, 40, 90]), np.array([15, 90, 150])),
        ]
    }

    found_objects = []

    for color_name, ranges in color_ranges.items():
        color_mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lower, upper in ranges:
            color_mask = cv.bitwise_or(color_mask, cv.inRange(hsv, lower, upper))

        color_mask = cv.morphologyEx(color_mask, cv.MORPH_OPEN, np.ones((3, 3), np.uint8))

        contours, _ = cv.findContours(color_mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)

        for cnt in contours:
            if cv.contourArea(cnt) < min_area:
                continue

            M = cv.moments(cnt)
            if M["m00"] == 0:
                continue

            u = int(round(M["m10"] / M["m00"]))
            v = int(round(M["m01"] / M["m00"]))
            found_objects.append((color_name, u, v))


    found_objects.sort(key=lambda item: item[1])
    return found_objects[:4]




def scan_isols():
    img = drone.camera().get_image()
    print(find_isol_px(img))




def main():
    global drone, found_leps

    drone.arm()
    drone.navigate_wait(frame_id="base_link", x=0.0, y=0.0, z=3.5, speed=1.0, yaw=nan)
    drone.navigate_wait(frame_id="map", x=1.0, y=1.0, z=3.5, speed=1.0, yaw=1.57)

    sub = drone.create_subscription(Image, '/main_camera/camera/image_raw', lep_callback, 1)

    while True:
        img = drone.camera().get_image()[:, 140:500]
        line = follow_wire(img)
        if not line:
            break


    drone.destroy_subscription(sub)

    found_leps = sequence(found_leps)
    pnt1, pnt2, pnt3 = calc_check_cords(found_leps)

    x1, y1, yaw1 = pnt1
    x2, y2, yaw2 = pnt2
    x3, y3, yaw3 = pnt3

    drone.navigate_wait(frame_id="base_link", x=0.0, y=0.0, z=2.0, speed=1.0, yaw=nan)

    drone.navigate_wait(frame_id="map", x=float(x1), y=float(y1), z=3.5, yaw=nan, speed=1.0)
    drone.navigate_wait(frame_id="map", x=float(x1), y=float(y1), z=1.1, yaw=yaw1, speed=0.5)
    print('Вот тут фоткаем жоска')
    scan_isols()
    drone.navigate_wait(frame_id="map", x=float(x1), y=float(y1), z=3.5, yaw=nan, speed=1.0)


    drone.navigate_wait(frame_id="map", x=float(x2), y=float(y2), z=3.5, yaw=nan, speed=1.0)
    drone.navigate_wait(frame_id="map", x=float(x2), y=float(y2), z=1.1, yaw=yaw2, speed=0.5)
    print('Вот тут фоткаем жоска')
    scan_isols()

    drone.navigate_wait(frame_id="map", x=float(x3), y=float(y3), z=1.1, yaw=yaw3, speed=0.5)
    print('Вот тут фоткаем жоска')
    scan_isols()

    drone.navigate_wait(frame_id="map", x=float(x2), y=float(y2), z=3.5, yaw=nan, speed=1.0)


    drone.navigate_wait(frame_id="map", x=0.0, y=0.0, z=3.5, speed=1.0, yaw=nan)
    drone.land()


if __name__ == '__main__':
    main()
