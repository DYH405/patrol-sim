from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator,TaskResult
import rclpy
import sys
import time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformListener,Buffer  # 坐标监听器
from tf_transformations import euler_from_quaternion,quaternion_from_euler 
from patrol_interfaces.srv import SpeechText
from patrol_interfaces.srv import CaptureImage
from lifecycle_msgs.srv import GetState
import csv # 实验指标落盘
from datetime import datetime
from pathlib import Path



class PatrolNode(BasicNavigator):
    def __init__(self,
                 node_name='patrol_node'):
        super().__init__(node_name)
        self.get_logger().info('patrol_node node started')
        # 声明相关参数
        self.declare_parameter('initial_point',[0.0,0.0,0.0]) # 初始点
        self.declare_parameter('target_point',[0.0,0.0,0.0,1.0,1.0,1.57]) # 目标点
        self.initial_pose = self.get_parameter('initial_point').value
        self.target_pose = self.get_parameter('target_point').value
        self.buffer_ = Buffer()  # 坐标监听器-缓冲区
        self.listener_ = TransformListener(self.buffer_,self)  # 坐标监听器
        self.speech_client_ = self.create_client(SpeechText,'speech_text')

        # 客户端-图像处理
        self.capture_client_ = self.create_client(CaptureImage,'capture_image')

        # 仅用于确认 AMCL 已收到 initial_pose：收到 /amcl_pose 即置位
        self.amcl_pose_seen = False
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.on_amcl_pose, qos_profile_sensor_data)

        # 重试机制
        self.declare_parameter('nav_retry_count', 2) # 导航重试次数
        self.declare_parameter('nav_fail_action', 'skip') # skip:跳过,stop:停止
        self.declare_parameter('max_rounds', 1) # 最大循环次数，默认值与 patrol_config.yaml 保持一致，实际以 yaml/launch 为准
        self.declare_parameter('csv_log_path', '~/ros2_ws/experiment_logs/patrol_runs.csv') # 实验指标CSV路径
        self.nav_retry_count = self.get_parameter('nav_retry_count').value
        self.nav_fail_action = self.get_parameter('nav_fail_action').value
        self.max_rounds = self.get_parameter('max_rounds').value # 最大循环次数
        self.csv_log_path = self.get_parameter('csv_log_path').value # 实验指标CSV路径
    def append_run_record(self, record):
        """
        record: dict
        向CSV追加一轮巡逻指标，文件不存在则先写表头
        写失败只warn，不影响巡逻主流程
        """
        header = ['run_id','start_time','end_time','total_goals',
                  'succeeded','failed','timeout','canceled','rejected',
                  'total_time_s','max_rounds','note']
        try:
            path = Path(self.csv_log_path).expanduser() # 展开~为绝对路径
            path.parent.mkdir(parents=True, exist_ok=True) # 目录不存在则防御性创建
            has_content = path.exists() and path.stat().st_size > 0 # 文件是否已有内容
            need_nl = False # 末行是否缺行尾（人工编辑后可能出现）
            if has_content:
                with open(path, 'rb') as fb:
                    fb.seek(-1, 2)
                    need_nl = fb.read(1) != b'\n' # 末字节非\n则需补行尾
            write_header = not has_content
            with open(path, 'a', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                if need_nl:
                    f.write('\r\n') # 补行尾，避免与上一条run粘连
                if write_header:
                    writer.writerow(header)
                writer.writerow([record.get(key, '') for key in header])
            self.get_logger().info(f'实验指标已写入：{path}')
        except Exception as e:
            self.get_logger().warn(f'实验指标写入失败：{str(e)}')
    def get_pose_by_xyyaw(self,x,y,yaw):
        '''
        return PoseStamped
        '''
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        # 返回顺序，xyzw
        quat = quaternion_from_euler(0,0,yaw)
        pose.pose.orientation.x = quat[0]
        pose.pose.orientation.y = quat[1]
        pose.pose.orientation.z = quat[2]
        pose.pose.orientation.w = quat[3]
        return pose
    def on_amcl_pose(self, msg):
        self.amcl_pose_seen = True

    def wait_nav2_active(self, timeout=60.0):
        """轮询 Nav2 生命周期：三个节点全部 ACTIVE 才返回 True"""
        names = ('bt_navigator', 'planner_server', 'controller_server')
        clients = {name: self.create_client(GetState, f'/{name}/get_state')
                   for name in names}
        active = set()
        attempts = {name: 0 for name in names}
        start_time = time.time()
        while time.time() - start_time <= timeout:
            for name in names:
                if name in active:
                    continue
                attempts[name] += 1
                self.get_logger().info(f'等待 {name} 激活（第 {attempts[name]} 次）')
                client = clients[name]
                if not client.service_is_ready():
                    continue
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, future, timeout_sec=0.3)
                result = future.result()
                if result is not None and result.current_state.id == 3: # 3=ACTIVE
                    active.add(name)
                    self.get_logger().info(f'{name} 已 ACTIVE')
            if len(active) == len(names):
                return True
            time.sleep(0.3)
        self.get_logger().error(
            f'Nav2 未在 {timeout:.0f} 秒内全部 ACTIVE，未激活：'
            f'{", ".join(n for n in names if n not in active)}')
        return False

    def init_robot_pose(self):
        """
        初始化机器人位姿,本身继承,使用self而不是nav
        """
        self.initial_pose = self.get_parameter('initial_point').value
        init_pose = self.get_pose_by_xyyaw(self.initial_pose[0],
                                           self.initial_pose[1],
                                           self.initial_pose[2])
        timeout = 60.0 # 等待 AMCL 确认 initial_pose 的总时限（秒）
        start_time = time.time()
        attempt = 0
        confirmed = False
        # 单发会在 DDS 发现完成前被丢弃（/initialpose 为 volatile QoS），改为每 2 秒重发一次
        while True:
            attempt += 1
            self.setInitialPose(init_pose)
            self.get_logger().info(
                f'第 {attempt} 次发布 initial_pose（已等待 {time.time() - start_time:.1f} 秒）')
            wait_until = min(time.time() + 2.0, start_time + timeout)
            while time.time() < wait_until:
                rclpy.spin_once(self, timeout_sec=0.2) # 处理 /amcl_pose 回调
                if self.amcl_pose_seen or self.initial_pose_received:
                    confirmed = True
                    break
                try:
                    self.buffer_.lookup_transform('map', 'odom', rclpy.time.Time())
                    confirmed = True
                    break
                except Exception:
                    pass
            if confirmed or time.time() - start_time >= timeout:
                break
        if not confirmed:
            self.get_logger().error(
                f'initial_pose 未被 AMCL 确认，等待超时（60 秒，已重发 {attempt} 次）')
            return False
        # 初始位姿必须先发：AMCL 收到后才会发布 map->odom，global_costmap 激活依赖 base_link->map；
        # 若在这里等 Nav2 ACTIVE，会形成 patrol 等 Nav2、Nav2 等 map、map 等 patrol 的三方互等。
        return True
    def get_target_points(self):
        """
        通过参数点获取目标点集合
        """
        points = []
        self.target_pose = self.get_parameter('target_point').value
        for index in range(int(len(self.target_pose)/3)): # index是循环次数
            x = self.target_pose[index*3]
            y = self.target_pose[index*3+1]
            yaw = self.target_pose[index*3+2]
            points.append([x,y,yaw]) # append:append object to list 把对象加到末尾
            self.get_logger().info(f'获取目标点{index}->{x},{y},{yaw}')
        return points
    def nav_to_pose(self,target_pose):
        """
        target_pose: PoseStamped
        新增:超时机制,导航超时60秒,取消任务
        """
        start_time = self.get_clock().now() # 记录开始时间
        timeout = 60.0 # 超时时间
        for reject_try in range(3): # 目标被拒：1 秒后重发，最多 3 次
            if self.goToPose(target_pose):
                break
            self.get_logger().warn(f'导航目标被拒绝（{reject_try + 1}/3）')
            if reject_try < 2:
                time.sleep(1.0)
        else:
            return 'rejected', 0.0
        is_timeout = False # 超时标志位
        elapsed = 0.0 # 防御性初始化，避免循环零次执行时 UnboundLocalError
        last_log_time = 0.0 # 日志节流-上次打印时间
        log_interval = 1.0 # 日志打印间隔(秒)
        while not self.isTaskComplete():
            rclpy.spin_once(self,timeout_sec=0.05) # 有就处理，没有等50ms再返回
            # 超时处理
            elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9 # 转换为秒
            if elapsed > timeout:
                self.cancelTask()
                is_timeout = True
                break
            # 导航中处理反馈
            feedback = self.getFeedback()
            if feedback is not None and elapsed - last_log_time >= log_interval: # 节流控制，降低日志频率
                self.get_logger().info(f'剩余距离：{feedback.distance_remaining}')
                last_log_time = elapsed
        # self.cancelTask()
        # 结果处理-统计信息
        result = self.getResult()
        if result == TaskResult.SUCCEEDED:
            return 'succeeded', elapsed
        elif result == TaskResult.FAILED:
            return 'failed', elapsed
        elif result == TaskResult.CANCELED:
            if is_timeout:
                return 'timeout', elapsed
            return 'canceled', elapsed
        else:
            return 'unknown', elapsed
    def get_current_pose(self):
        """
        获取当前机器人位姿，有限重试后返回
        """
        max_retries = 5
        for i in range(max_retries):
            try:
                result = self.buffer_.lookup_transform('map', 'base_footprint',
                                                        rclpy.time.Time(seconds=0.0),
                                                        rclpy.time.Duration(seconds=1.0))
                transform = result.transform
                self.get_logger().info(f'平移：{transform.translation}')
                return transform
            except Exception as e:
                self.get_logger().info(f'获取坐标变换失败({i+1}/{max_retries})：{str(e)}')
        self.get_logger().error('获取坐标变换失败，请检查导航是否正常')
        return None

    def speak_text(self,text):
        """
        text: str
        回调函数存放在内部，避免变量无法传递
        且直接调用,无需self.前缀
        """
        for i in range(5): # 重试5次
            if self.speech_client_.wait_for_service(timeout_sec=1.0):
                break
        else:
            self.get_logger().error('语音合成服务未就绪,重试5次失败')
            return

        request = SpeechText.Request()
        request.text = text
        future = self.speech_client_.call_async(request)
        # 先进行注释，减少阻塞-推荐方案：多线程
        #rclpy.spin_until_future_complete(self,future)
        # 回调函数-内部子函数无需self.前缀
        def speech_done(future):
            response = future.result()
            if response is not None:
                if response.result == True:
                    self.get_logger().info(f'语音合成成功：{text}')
                else:
                    self.get_logger().info(f'语音合成失败：{text}')
            else:
                self.get_logger().warn('服务请求失败')
        future.add_done_callback(speech_done)


    def record_img(self): # 保存图片-客户端调用
        """
        保存图片-客户端调用
        """
        for i in range(5): # 重试5次
            if self.capture_client_.wait_for_service(timeout_sec=1.0):
                break
        else:
            self.get_logger().error('图片保存服务未就绪,重试5次失败')
            return

        # 请求体为空:保存路径与位姿由服务端 image_capture_node 自己决定,
        #   客户端再传一份就成了两份真相,落盘位姿还可能比请求前查到的旧。
        request = CaptureImage.Request() # 请求-无参数请求
        # 用 call_async 不用 call():本节点没有独立 spin 线程,同步等待会堵住
        #   nav_to_pose 里的 spin_once,服务端最坏约 5 s(5 次 TF 重试×1 s)。
        future = self.capture_client_.call_async(request)

        def record_done(future):
            response = future.result()
            if response is not None:
                if response.result == True:
                    self.get_logger().info(f'图片保存成功')
                else:
                    self.get_logger().info(f'图片保存失败')
            else:
                self.get_logger().warn('服务请求失败')
        future.add_done_callback(record_done)


        
def main():
    rclpy.init()

    patrol = PatrolNode()  #节点
    patrol.speak_text('正在准备初始化位置')

    if not patrol.init_robot_pose(): # 初始化机器人位姿
        patrol.get_logger().error('initial_pose 未被 AMCL 确认，初始化失败，退出')
        rclpy.shutdown()
        sys.exit(2)
    patrol.speak_text('初始化位置完成')
    # 初始位姿已确认，Nav2 才有 map->odom 可激活；等三个生命周期节点 ACTIVE 后再发第一个导航目标
    if not patrol.wait_nav2_active(): # 60 秒预算，三个节点全部 ACTIVE 才继续
        patrol.get_logger().error('Nav2 未全部 ACTIVE，退出')
        rclpy.shutdown()
        sys.exit(2)
    # 初始化计数
    round_count = 0 # 轮数计数
    total_success = 0 # 全程成功计数
    total_failed = 0 # 全程失败计数
    total_timeout = 0 # 全程超时计数
    total_canceled = 0 # 全程取消计数
    total_rejected = 0 # 全程拒绝计数

    while rclpy.ok() and round_count < patrol.max_rounds:

        # 轮次计时-开始
        round_start_time = patrol.get_clock().now()
        round_start_wall = datetime.now() # 墙上时钟-用于CSV起止时间与run_id
        patrol_failed = False # 导航失败标志
        success_count = 0 # 每轮清零
        timeout_count = 0
        canceled_count = 0
        rejected_count = 0
        failed_count = 0
        rclpy.spin_once(patrol,timeout_sec=0.0) # 有就处理，没有就直接返回
        points = patrol.get_target_points()
        round_count += 1 # 轮数计数
        for point in points:
            rclpy.spin_once(patrol,timeout_sec=0.0) # 有就处理，没有就直接返回
            x,y,yaw = point[0],point[1],point[2]
            target_pose = patrol.get_pose_by_xyyaw(x,y,yaw) # 目标点
            patrol.speak_text(f'正在导航到目标点：{x},{y},{yaw}')
            nav_succeeded = False
            for attempt in range(patrol.nav_retry_count + 1):
                status, nav_time = patrol.nav_to_pose(target_pose)
                if status == 'succeeded':
                    nav_succeeded = True
                    break
                elif status in ('rejected', 'canceled'):
                    patrol.get_logger().warn(f'导航{status}，确定性失败，不重试')
                    break
                if attempt < patrol.nav_retry_count:
                    patrol.get_logger().warn(
                        f'导航{status}，第{attempt+1}次重试（共{patrol.nav_retry_count}次）')
                else:
                    patrol.get_logger().error(f'导航{status}，重试耗尽')
            if nav_succeeded:
                success_count += 1
                patrol.speak_text(f'已经到达目标点：{x},{y},{yaw}，正在保存图片...')
                patrol.record_img()
                pose_result = patrol.get_current_pose()
                if pose_result is None:
                    patrol.get_logger().warn(f'目标点{x},{y},{yaw}位姿获取失败，跳过记录')
            else:
                if status == 'timeout':
                    timeout_count += 1
                elif status == 'canceled':
                    canceled_count += 1
                elif status == 'rejected':
                    rejected_count += 1
                else:
                    failed_count += 1 # 仅统计timeout/canceled/rejected之外的失败
                if patrol.nav_fail_action == 'stop':
                    patrol_failed = True
                    break
        round_elapsed_time = (patrol.get_clock().now() - round_start_time).nanoseconds / 1e9
        total_points = len(points)  # 总目标点数
        patrol.get_logger().info(
            f'第{round_count}轮完成，'
            f'成功{success_count}/{total_points},'
            f'失败{failed_count}, 超时{timeout_count}, 拒绝{rejected_count},'
            f'耗时{round_elapsed_time:.1f}秒'
            )
        total_success += success_count
        total_failed += failed_count
        total_timeout += timeout_count
        total_canceled += canceled_count
        total_rejected += rejected_count
        patrol.append_run_record({
            'run_id': f'{round_start_wall.strftime("%Y%m%d_%H%M%S")}_r{round_count}',
            'start_time': round_start_wall.strftime('%Y-%m-%dT%H:%M:%S'),
            'end_time': datetime.now().strftime('%Y-%m-%dT%H:%M:%S'),
            'total_goals': total_points,
            'succeeded': success_count,
            'failed': failed_count,
            'timeout': timeout_count,
            'canceled': canceled_count,
            'rejected': rejected_count,
            'total_time_s': round(round_elapsed_time, 1),
            'max_rounds': patrol.max_rounds,
            'note': 'stopped_on_failure' if patrol_failed else 'completed',
        })
        if patrol_failed:
            break
    patrol.get_logger().info(
        f'巡逻结束，全程统计：'
        f'成功{total_success}, 失败{total_failed}, '
        f'超时{total_timeout}, 取消{total_canceled}, 拒绝{total_rejected}'
    )
    patrol.destroy_node()
    rclpy.shutdown()