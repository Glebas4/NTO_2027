import sys
import math
import rclpy
import random
from ros_gz_interfaces.srv import SpawnEntity, DeleteEntity
import subprocess
import os
import signal

x_min = 0
x_max = 9

y_min = 1
y_max = 9

map_x_cent = 4.5
map_y_cent = 4.5


def get_dist(cords) -> float:    # cords = [[x1, y1], [x2, y2]]
    x1, y1 = cords[0]
    x2, y2 = cords[1]

    dx = x1 - x2
    dy = y1 - y2

    return math.sqrt(dx**2 + dy**2)



def gen_lep_cords() -> list:
    global x_min, x_max, y_min, y_max
    cords = []

    x1 = round(random.uniform(x_min, x_max), 2)
    y1 = round(random.uniform(y_min, y_max), 2)

    cords.append((x1, y1))

    dx = x1 - map_x_cent
    dy = y1 - map_y_cent

    if dx < 0:
        x_min = x1 + 2
        x_max -= 3

    else:
        x_max = x1 - 2
        x_min += 3

    if dy > 0:
        y_max = y1 - 2
        y_min += 3

    else:
        y_min = y1 + 2
        y_max -= 3


    #while len(cords) < 2:
    x2 = round(random.uniform(x_min, x_max), 2)
    y2 = round(random.uniform(y_min, y_max), 2)

    cords.append((x2, y2))


    if dx < 0:
        x_min = x1 + 4
        x_max = 8
    else:
        x_max = x1 - 4
        x_min = 0

    if dy > 0:
        y_max = y1 - 4
        y_min = 1
    else:
        y_min = y1 + 4
        y_max = 8


    while len(cords) < 3:
        x3 = round(random.uniform(x_min, x_max), 2)
        y3 = round(random.uniform(y_min, y_max), 2)

        d_1_3 = get_dist(((x3, y3), (x1, y1)))

        if d_1_3 > 5 and d_1_3 < 10 and get_dist(((x2, y2), (x3, y3))) > 2.5:
            cords.append((x3, y3))



    return cords



def gen_rots(cords: list) -> list:
    x1, y1 = cords[0]
    x2, y2 = cords[1]
    x3, y3 = cords[2]
    
    dx = x1-x2
    dy = y1-y2
    ang1 = math.atan((abs(dx)/abs(dy))) + math.pi/2


    if dx > 0:
        if dy < 0:
            ang1 = math.pi/2 + ang1
        else:
            ang1 = 3*math.pi/2 - ang1

    else:
        if dy > 0:
            ang1 = 3*math.pi/2 + ang1
        else:
            ang1 = math.pi/2 - ang1

    dx = x3 - x2
    dy = y3 - y2

    ang3 = math.atan((abs(dx)/abs(dy))) + math.pi/2

    if dx > 0:
        if dy < 0:
            ang3 = math.pi/2 + ang3
        else:
            ang3 = 3*math.pi/2 - ang3

    else:
        if dy > 0:
            ang3 = 3*math.pi/2 + ang3
        else:
            ang3 = math.pi/2 - ang3

    ang1 = random.choice([ang1, ang1 + math.pi])
    ang2 = random.choice([ang1, ang1 + math.pi])
    ang3 = random.choice([ang3, ang3 + math.pi])

    return [ang1, ang2, ang3]





def is_ros_node_running(node_name: str) -> bool:
    result = subprocess.run(['ros2', 'node', 'list'], capture_output=True, text=True)
    active_nodes = result.stdout.splitlines()
    for name in active_nodes:
        if name == node_name:
            return True

    return False



def spawn_sdf(length: float, x: float, y: float, z: float, yaw: float, i):
    req = SpawnEntity.Request()
    req.entity_factory.name = f'wire_{i+1}'
    req.entity_factory.sdf = f"""
    <?xml version="1.0" encoding="UTF-8"?>
    <sdf version="1.9">
    <model name="wire">
        <static>true</static>
        <link name="link">
        <visual name="visual">
            <pose>0 0 0 0 0 0</pose>
            <geometry>
            <mesh>
                <uri>model://wire/wire.glb</uri>
                <scale>{length} 1 1</scale>
            </mesh>
            </geometry>
        </visual>
        </link>
    </model>
    </sdf>"""

    req.entity_factory.pose.position.x = x
    req.entity_factory.pose.position.y = y
    req.entity_factory.pose.position.z = z
    req.entity_factory.pose.orientation.z = float(math.sin(yaw / 2.0))
    req.entity_factory.pose.orientation.w = float(math.cos(yaw / 2.0))

    return req




def gen_wires(client, node, isol_cords) -> None:
    #name = 'fff'
    #duals = gen_duals()

    l1 = get_dist((isol_cords[0][:2], isol_cords[4][:2]))
    l2 = get_dist((isol_cords[0][:2], isol_cords[6][:2]))

    x1, y1 = isol_cords[0][:2]

    if l1 < l2:
        x2, y2 = isol_cords[4][:2]
    else:
        x2, y2 = isol_cords[6][:2]


    dx = x1 - x2
    dy = y1 - y2

    length = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx) + 3.1415

    for i in range(4):
        x, y, z = isol_cords[i]
        z -= 0.14
        req = spawn_sdf(length, x, y, z, yaw, i)
        client.call_async(req)
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future)
        print(f'Результат спавна проводульки {i+1}:', future.result().success)

    x1, y1 = isol_cords[6][:2]
    x2, y2 = isol_cords[4][:2]
    x3, y3 = isol_cords[8][:2]
    x4, y4 = isol_cords[10][:2]

    ls = [
    [get_dist([[x1, y1], [x4, y4]]), [1, 4]],
    [get_dist([[x1, y1], [x3, y3]]), [1, 3]],
    [get_dist([[x2, y2], [x4, y4]]), [2, 4]],
    [get_dist([[x2, y2], [x3, y3]]), [2, 3]] 
    ]

    cords = [
        [x1, y1],
        [x2, y2],
        [x3, y3],
        [x4, y4]
    ]

    mini = ls[0][0]
    para1 = ls[0]
    for l in ls:
        if l[0] < mini:
            mini = l[0]
            para1 = l

    sp = [1, 2, 3, 4]
    inds = []
    for i in range(len(sp)):
        if not sp[i] in para1[1]:
            inds.append(sp[i])

    para2 = [get_dist([cords[inds[0]-1], cords[inds[1]-1]]), inds]

    x, y = cords[para1[1][0] - 1]
    x2, y2 = cords[para1[1][1] - 1]

    dx = x - x2
    dy = y - y2

    length = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx) + 3.1415

    req = spawn_sdf(length, x, y, 1.04, yaw, 4)
    client.call_async(req)
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    print(f'Результат спавна проводульки 5:', future.result().success)

    req = spawn_sdf(length, x, y, 0.74, yaw, 5)
    client.call_async(req)
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    print(f'Результат спавна проводульки 6:', future.result().success)
    

    x, y = cords[para2[1][0] - 1]
    x2, y2 = cords[para2[1][1] - 1]

    dx = x - x2
    dy = y - y2

    length = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx) + 3.1415

    req = spawn_sdf(length, x, y, 1.04, yaw, 6)
    client.call_async(req)
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    print(f'Результат спавна проводульки 7:', future.result().success)

    req = spawn_sdf(length, x, y, 0.74, yaw, 7)
    client.call_async(req)
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    print(f'Результат спавна проводульки 8:', future.result().success)

    


def gen_leps(client, node, rots, cords) -> list:
    #rots = gen_rots(cords)
    data = []

    for i in range(3):
        data.append((cords[i][0], cords[i][1], rots[i]))


    for i, dat in enumerate(data, 1):
        req = SpawnEntity.Request()
        req.entity_factory.name = f'lep_{i}'
        req.entity_factory.sdf_filename = '/home/pi/clover2-dev/src/clover2-sim/clover2_gz_sim/models/lep_model/model.sdf'
        req.entity_factory.pose.position.x = dat[0]
        req.entity_factory.pose.position.y = dat[1]
        req.entity_factory.pose.position.z = 0.0

        req.entity_factory.pose.orientation.x = 0.0
        req.entity_factory.pose.orientation.y = 0.0
        req.entity_factory.pose.orientation.z = math.sin(dat[2] / 2.0)
        req.entity_factory.pose.orientation.w = math.cos(dat[2] / 2.0)

                    # 3. Отправляем запрос и ждём результат
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future)
        print(f'Результат спавна ЛЭП {i}:', future.result().success)

    return data



def gen_isolators(client, node, data:list) -> list:
    isol_cords = []
    for lep in data:
        x = lep[0]
        y = lep[1]
        ang = lep[2]

        x1 = x + math.cos(ang)*0.6
        y1 = y + math.sin(ang)*0.6

        x2 = x - math.cos(ang)*0.6
        y2 = y - math.sin(ang)*0.6



        isol_cords.append([x1, y1, 1.18])
        isol_cords.append([x1, y1, 0.88])

        isol_cords.append([x2, y2, 1.18])
        isol_cords.append([x2, y2, 0.88])

    used = []
    variki = ['red', 'black', 'brown']

    for i, cord in enumerate(isol_cords, 1):
        req = SpawnEntity.Request()
        req.entity_factory.name = f'isol_{i}'
        if i > 10:
            if len(used) < 3:
                if 'red' in used:
                    variki.pop(0)
                if 'black' in used:
                    variki.pop(1)
                if 'brown' in used:
                    variki.pop(2)

        color = random.choice(variki)
        if not color in used:
            used.append(color)
        req.entity_factory.sdf_filename = f'/home/pi/clover2-dev/src/clover2-sim/clover2_gz_sim/models/isol_{color}/model.sdf'
        req.entity_factory.pose.position.x = cord[0]
        req.entity_factory.pose.position.y = cord[1]
        req.entity_factory.pose.position.z = cord[2]

        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future)
        print(f'Результат спавна изолятора {i}:', future.result().success)

    return isol_cords



def remove(client, node):
    for i in range(1, 4):
        req = DeleteEntity.Request()
        req.entity.name = f'lep_{i}'
        req.entity.type = 2  # 2 = MODEL (тип сущности в Gazebo)

        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future)
        print(f'Результат удаления ЛЭП {i}:', future.result().success)

    for i in range(1, 13):
        req = DeleteEntity.Request()
        req.entity.name = f'isol_{i}'
        req.entity.type = 2  # 2 = MODEL (тип сущности в Gazebo)

        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future)
        print(f'Результат удаления изолятора {i}:', future.result().success)

    for i in range(1, 9):
        req = DeleteEntity.Request()
        req.entity.name = f'wire_{i}'
        req.entity.type = 2  # 2 = MODEL (тип сущности в Gazebo)

        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future)
        print(f'Результат удаления провода {i}:', future.result().success)



def main():
    rclpy.init()
    node = rclpy.create_node('simple_spawner')


    if sys.argv[1] == 'gen':
        client = node.create_client(SpawnEntity, '/world/clover2_aruco/create')

        bridge = None

        if not client.wait_for_service(timeout_sec=1.0):
            bridge = subprocess.Popen(
                [
                    "ros2", "run", "ros_gz_bridge", "parameter_bridge",
                    "/world/clover2_aruco/create@ros_gz_interfaces/srv/SpawnEntity"
                ],
                start_new_session=True
            )

        client.wait_for_service()
        lep_cords = gen_lep_cords()
        rots = gen_rots(lep_cords)
        data = gen_leps(client, node, rots, lep_cords)
        isol_cords = gen_isolators(client, node, data)
        gen_wires(client, node, isol_cords)



    elif sys.argv[1] == 'clear':
        client = node.create_client(DeleteEntity, '/world/clover2_aruco/remove')

        bridge = None

        if not client.wait_for_service(timeout_sec=1.0):
            bridge = subprocess.Popen(
                [
                    'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                    '/world/clover2_aruco/remove@ros_gz_interfaces/srv/DeleteEntity'
                ],
                start_new_session=True
            )

        client.wait_for_service()
        remove(client, node)



    if bridge is not None:
        os.killpg(os.getpgid(bridge.pid), signal.SIGTERM)


    node.destroy_node()
    rclpy.shutdown()



if __name__ == '__main__':
    main()
