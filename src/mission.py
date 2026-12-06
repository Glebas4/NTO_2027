import cv2 as cv
import numpy as np
from clover2 import Clover2
from clover2_fcu_bridge.navigation_task import NavigationAbortedError
import math
import time
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from std_msgs.msg import String
import json


mark_z = 0.3
#mark_z = 0.7
#mark_z = 0.5
min_area = 0


drone = Clover2()
time.sleep(5)


info = drone.camera().get_camera_info().k
fx = info[0]
fy = info[4]
cx = info[2]
cy = info[5]


found_leps = []
nan = float('nan')
ordered = False

bridge = CvBridge()
pub = drone.create_publisher(String, '/insulators', 1)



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


        vx, vy, x0, y0 = cv.fitLine(pts, cv.DIST_L2, 0, 0.01, 0.01).flatten()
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
            pass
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

#    crop_left = 0
#    crop_up = 0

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

    u = (M["m10"] / M["m00"]) #+ crop_left
    v = (M["m01"] / M["m00"]) #+ crop_up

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




def sequence(leps_cords: list) -> list: #lep_1 -> lep_2 -> lep_3
    res = [None, None, None]

    a = leps_cords[0]
    b = leps_cords[1]
    c = leps_cords[2]

    dist = {
            get_dist(a, (1.0, 1.0)): a,
            get_dist(b, (1.0, 1.0)): b,
            get_dist(c, (1.0, 1.0)): c
            }


    mini = min(dist.keys())

    res[0] = dist[mini]
    dist.pop(mini)

    maxi = max(dist.keys())
    res[2] = dist[maxi]
    dist.pop(maxi)

    res[1] = dist[list(dist.keys())[0]]

    return res




def lep_callback(msg: Image) -> None:
    global found_leps, ordered
    img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8") #[120:360, 200:440]
    if len(found_leps) < 3:
        point = find_lep(img)
        if point[0] is not None:
            is_new = True

            if point[0] < 0 or point[1] < 0:
                is_new = False

            for cord in found_leps:
                if get_dist(point, cord) < 2:
                    is_new = False
                    break

            if is_new:
                found_leps.append(point)
                print(f'! lep found at x = {point[0]}; y = {point[1]} !')

    elif not ordered and len(found_leps) == 3:
        found_leps = sequence(found_leps)
        ordered = True

    msg = String()
    data = ''

    for i, pnt in enumerate(found_leps, 1):
        data += f'lep_{i}: x = {pnt[0]}, y = {pnt[1]} | '

    msg.data = json.dumps(data)
    pub.publish(msg)





def main():
    global drone, found_leps


    drone.arm()
    drone.navigate_wait(frame_id="base_link", x=0.0, y=0.0, z=3.5, speed=1.0, yaw=nan)

    drone.create_subscription(Image, '/main_camera/camera/image_raw', lep_callback, 1)

    drone.navigate_wait(frame_id="map", x=1.0, y=1.0, z=3.5, speed=1.0, yaw=1.57)

#    sub = drone.create_subscription(Image, '/main_camera/camera/image_raw', lep_callback, 1)

    while True:
        img = drone.camera().get_image()[:, 140:500]
        line = follow_wire(img)
        if not line:
            break


#    drone.destroy_subscription(sub)

    drone.navigate_wait(frame_id="map", x=0.0, y=0.0, z=3.5, speed=1.0, yaw=1.57)
    drone.land()


if __name__ == '__main__':
    main()
