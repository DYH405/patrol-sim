"""给 /imu 重发一份协方差可信、且已扣除静置零偏的副本（/imu/fixed）。

【2026-11-29 更正，推翻本文件初版的核心前提】
  初版写「gazebo_ros_imu_sensor 只搬数值、不填协方差、与 SDF <noise> 解耦」。
  该说法已被运行时实测推翻：`ros2 topic info /imu -v` 显示唯一发布者就是
  gazebo_ros_imu_controller，其填出的协方差逐位等于 xacro 中 stddev 的平方
  （陀螺 6.11e-4^2 = 3.733e-7、加计 4.90e-3^2 = 2.401e-5）。机理见
  /opt/ros/humble/include/gazebo_ros/utils.hpp 的 NoiseVariance：Gaussian 返回
  stddev 的平方、no noise 返回 0、custom 返回 -1。故「R 为 0 导致 K 退化为 1」
  这一预注册陷阱在本环境不会触发，初版据此写的「必须先补协方差再加噪声」
  顺序约束不再成立。旧段保留于 BUGLOG 作为负结果。

那本节点为什么还需要（三条职责，缺一不可）：
  1) R 校正。插件只按 SDF 的 stddev 填方差，不含接触求解器带来的物理抖动。
     实测静置总 stdev 1.0866e-3 rad/s，方差 1.1807e-6，而插件填 3.733e-7，
     低估约 3.16 倍。EKF 用被低估的 R 会把 IMU 权重给大，故默认用实测值覆盖，
     并用 use_upstream_cov 保留切回插件值的退路。
  2) 零偏扣除。插件不做，见下方长注释。
  3) orientation 置 -1。插件对没有 noise 块的 orientation 走 no noise 分支填 0，
     而 REP-145 的 0 表示「完美真值」，EKF 会把世界真值航向全量采纳，
     使 T3 的航向对比失去意义。故无条件覆盖为 -1（表示该子块不提供）。

零偏扣除为什么必须做（不是可选优化）：
  imu.urdf.xacro 的 imu_bias 开关会给 angular_velocity.z 施加 0.01745 rad/s
  （1 deg/s）的常值偏置，模拟真实 MEMS 陀螺的零偏。robot_localization 的
  imu0 配置为 differential: false，即把 vyaw 当绝对角速度测量，不会扣除常值偏置；
  单轮巡逻约 200 s，1 deg/s 累积约 200 deg。故不扣除时 EKF 的航向必然崩，
  这与「协方差填得准不准」无关——协方差是权重，补不了未建模的常值偏差。
  为什么不能靠 differential: true 抵消：differential 是对该量做时间差分，
  对 vyaw 差分得到的是角加速度而非角速度，常值虽被消掉但物理量语义已错，
  EKF 会拿角加速度当角速度融合，比带偏更糟。零偏只能显式扣除。

为什么是「旁路重发」而不是改插件：
  不改第三方插件，重发一份修正后的消息，与 BUGLOG 里 /odom 的处置（V3 relay）
  同一手法，便于在报告里统一叙述。

为什么挂 patrol_odom_tf：
  该包已有 console_scripts 骨架、且全仓对它的引用为 0（休眠包），新增节点
  不触碰主 launch。EKF 的接线是 T2 的事，本节点只负责产出正确的消息。
"""

import statistics
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu


class CalibrationFailed(Exception):
    """零偏标定不可信。用异常而非返回值，是为了让它穿过 rclpy 的回调边界。

    rclpy 的回调没有返回值通道，若只在回调里置一个标志位，就必须在主循环
    另加轮询；抛异常可直接中断 spin 并在 main 里统一处理退出码，路径更短。
    """


class ImuCovarianceFix(Node):

    def __init__(self):
        super().__init__('imu_covariance_fix')

        # 输入/输出话题做成参数而不是写死，是为了将来若 Gazebo 插件开始自己填
        # 协方差，可以直接把这个节点从链路里摘掉，不用改代码。
        in_topic = self.declare_parameter('in_topic', '/imu').value
        out_topic = self.declare_parameter('out_topic', '/imu/fixed').value

        # gyro_stddev 6.11e-4 rad/s —— SDF 里配置的白噪声 stddev，只用于与上游
        # 比对，不用于填 R。值来源：ICM-42670-P p10 Table 1 噪声密度
        # 0.007 deg/s/sqrt(Hz)，按 sigma = ND*sqrt(f_s/2)、f_s 取本 URDF 的
        # update_rate 50 Hz 得 0.007*5 = 0.035 deg/s = 6.109e-4 rad/s。
        # 为什么 f_s 用 50 而不用真机 25 或驱动 10：注入的是仿真消息，消费者是
        # ekf.yaml 的 frequency 50；按 10 Hz 算会偏小 sqrt(5) 倍，量纲对不上。
        gyro_stddev = self.declare_parameter('gyro_stddev', 6.11e-4).value

        # gyro_stddev_meas 1.0866e-3 rad/s —— 实测静置总抖动，用于填 R。
        # 为什么不用配置值 6.11e-4：插件只按 SDF 填方差，不含接触求解器带来的
        # 物理抖动。实测总 stdev 1.0866e-3，方差 1.1807e-6，对配置方差 3.733e-7
        # 是 3.16 倍；用配置值等于宣称 IMU 比实际准 3.16 倍，EKF 会把权重给大。
        # 为什么取 1.0866e-3 而不是另一处记录的 1.2427e-3：同一工况两次记录差
        # 14%，换算方差差 31%，未经复测区分（2026-11-29 12:06 裁决不复测），
        # 取两者中较大的 stdev 即较小的方差，即对 IMU 更保守的一侧。
        # 改掉会怎样：R 变大则 IMU 权重变小、融合更靠 /odom；R 变小则反之。
        gyro_stddev_meas = self.declare_parameter('gyro_stddev_meas', 1.0866e-3).value

        # use_upstream_cov 默认 false：用上面的实测方差覆盖上游，并打一行 WARN
        # 记录上游值，避免「插件改了数值、本节点仍写旧值」的静默过期覆盖。
        # 置 true 则原样透传插件按 SDF 算出的协方差（等于接受 3.16 倍低估），
        # 留作可回退开关：若日后插件改为读取真实误差模型，可直接切回而不改代码。
        use_upstream_cov = self.declare_parameter('use_upstream_cov', False).value
        if not isinstance(use_upstream_cov, bool):
            raise TypeError(
                'use_upstream_cov must be a YAML boolean, got %r (%s); '
                'drop the quotes: -p use_upstream_cov:=true'
                % (use_upstream_cov, type(use_upstream_cov).__name__)
            )

        # 加计 sigma 4.90e-3 m/s2：同规格书 p11 Table 2 的 100 micro-g/sqrt(Hz)，
        # 100e-6*9.80665 = 9.807e-4 m/s2/sqrt(Hz)，*5 = 4.903e-3 m/s2。
        # 为什么这里不做实测覆盖（与陀螺不同）：imu0_config 的 ax/ay/az 全为 false，
        # 该块不参与融合，做实测覆盖对结果零影响，只会多维护一个无用的实测值。
        # 填它只是为了消息字段自洽（缺字段比填错更容易在别的消费者那里出问题）。
        accel_stddev = self.declare_parameter('accel_stddev', 4.90e-3).value

        # orientation_covariance 首元素取 -1，是 REP-145 的约定：表示该协方差
        # 子块「不提供」。为什么不填真实量级：仿真 IMU 的 orientation 由父连杆
        # 世界位姿直接导出、本身就是真值，不存在可估的噪声；填任何正数都等于
        # 对一条真值测量主动降权，会让 EKF 的航向反而更依赖会漂的 vyaw 积分。
        # 与 ekf.yaml 的耦合：yaw 仍为 true 时 -1 会被 r_l 当作无效姿态处理，
        # 故这一项必须与「yaw 改 false」同时生效，不能只改一边。
        orientation_cov0 = self.declare_parameter('orientation_cov0', -1.0).value

        # bias_calib 默认 true：默认即「零偏+噪声+扣除」这一组，不标定态才需显式
        # 传 -p bias_calib:=false。为什么不默认 false：若默认关，正常工况要靠人工
        # 传参才成立，一旦漏传就静默退化成不扣除态（航向累积约 200 deg 的必崩
        # 工况），且日志上看不出区别。2026-11-29 12:06 已取消「不标定」作为实验组，
        # 但该开关保留，用于需要单独观察偏置影响时的手工对照。
        bias_calib = self.declare_parameter('bias_calib', True).value
        # 必须显式拒绝字符串：`-p bias_calib:="false"`（带引号）经 YAML 解析成
        # 字符串而非布尔，而 Python 里 bool('false') 为 True，开关会静默失效、
        # 不扣除态永远切不出来且无任何报错。与 xacro 三元表达式的坑同源，故显式失败。
        # [2026-11-29 13:31 更正：上面的归因已被实测推翻，原文保留作负结果]
        #   实测命令 `-p 'bias_calib:="false"'`（单引号包住整 token，让字符串活着
        #   到 ROS 2 手里）报的错**不是**下面这段 isinstance 检查，而是 rclpy 在
        #   declare_parameter 阶段就拒绝：
        #     InvalidParameterTypeException: Trying to set parameter 'bias_calib'
        #     to 'false' of type 'STRING', expecting type 'BOOL'
        #     （rclpy/node.py:738，异常从 declare_parameter 抛出）
        #   原因：默认值 True 使该参数在声明时即为 BOOL 型，rclpy 对类型不符的
        #     override 直接抛异常，控制流根本到不了本节点代码。
        #   推论：这段 isinstance 检查在本参数上**不可达**，是死代码级的冗余保险；
        #     真正生效的保护是 rclpy 的声明期类型检查，它比本段检查更早也更强。
        #   为什么仍保留：不作为主防线，仅作「日后若把默认值改成字符串类型」或
        #     「经 ros2 param set 传入字符串」时的兜底；删掉不改变任何现有行为，
        #     保留也不产生误判，故按最小改动原则留着。
        #   附带修正一条验证口径：本机 bash 会剥掉 `-p bias_calib:="false"` 里的
        #     双引号，实际传给 ROS 2 的是布尔 false，走的是「关闭标定」正常路径。
        #     要验证守卫必须写成 -p 'bias_calib:="false"'，否则验证对象就错了。
        if not isinstance(bias_calib, bool):
            raise TypeError(
                'bias_calib must be a YAML boolean, got %r (%s); '
                'drop the quotes: -p bias_calib:=false'
                % (bias_calib, type(bias_calib).__name__)
            )

        # calib_start_delay 默认 5.0 s：跳过 spawn 落地后的接触求解器振荡。实测
        # spawn 后数秒内 angular_velocity.z 的 stdev 达 1.5903e-3，静置后回落到
        # 1.0866e-3 或 1.2427e-3（同一工况两次记录，未经复测区分，见 gyro_stddev_meas），
        # 故前 5 s 的样本会把中位数和 stdev 同时带偏。
        calib_start_delay = float(self.declare_parameter('calib_start_delay', 5.0).value)

        # calib_window 默认 3.0 s：50 Hz 下约 150 个样本，中位数的标准误约
        # 1.25*sigma/sqrt(n) = 1.25*1.09e-3/12.25 = 1.11e-4 rad/s，相对 1 deg/s
        # 的偏置量级为 0.6%，足够；窗口再长会拖慢首次可用时间，再短则样本不足。
        calib_window = float(self.declare_parameter('calib_window', 3.0).value)

        self._calib_enabled = bias_calib
        self._calib_start_delay = calib_start_delay
        self._calib_window = calib_window
        # 状态机四态：disabled（开关关）/ pending（采样中）/ done（已扣除）/
        # failed（不可信）。failed 与 done 分开而不是用「偏置为 0」表示，是为了
        # 让日志与行为都显式，避免「看起来扣了其实没扣」。
        # failed 不再是终态而是退出前的过渡态，见 _finish_calibration 的 fail fast。
        self._calib_state = 'pending' if self._calib_enabled else 'disabled'
        self._calib_samples = []
        self._t_first = None
        self._bias_z = 0.0
        self._hold_logged = False

        # 协方差是方差不是标准差：R 的对角元单位是 (物理量)^2，直接填 sigma 会
        # 把权重算大 sigma 倍。此处一次算好，避免每帧重复平方。
        # 陀螺用实测 stddev（gyro_stddev_meas）而非 SDF 配置值（gyro_stddev），
        # 后者只用于与上游比对，见上方参数处的推导。
        self._gyro_cov = [gyro_stddev_meas ** 2, 0.0, 0.0,
                          0.0, gyro_stddev_meas ** 2, 0.0,
                          0.0, 0.0, gyro_stddev_meas ** 2]
        self._accel_cov = [accel_stddev ** 2, 0.0, 0.0,
                           0.0, accel_stddev ** 2, 0.0,
                           0.0, 0.0, accel_stddev ** 2]
        self._orientation_cov0 = orientation_cov0
        self._gyro_stddev_sdf = gyro_stddev
        self._use_upstream_cov = use_upstream_cov

        # 订阅用 BEST_EFFORT：Gazebo 的传感器发布者可能是 reliable 也可能是
        # best_effort，而 best_effort 订阅者能兼容两者、反过来则不兼容。
        # 这里选兼容性更宽的一侧，避免因 QoS 不匹配静默收不到数据。
        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # 发布用 RELIABLE：下游 robot_localization 的订阅 QoS 是 reliable，
        # best_effort 发布者与 reliable 订阅者不兼容，会连不上。
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.pub = self.create_publisher(Imu, out_topic, pub_qos)
        self.sub = self.create_subscription(Imu, in_topic, self._on_imu, sub_qos)

        self._seen = 0
        self.get_logger().info(
            'imu_covariance_fix: %s -> %s, gyro_var=%.3e accel_var=%.3e orient_cov0=%.1f'
            % (in_topic, out_topic, self._gyro_cov[0], self._accel_cov[0],
               self._orientation_cov0)
        )
        if self._calib_enabled:
            self.get_logger().info(
                'zero-bias calibration armed: delay=%.1fs window=%.1fs, '
                'publishing held until calibration decides'
                % (self._calib_start_delay, self._calib_window)
            )
        else:
            self.get_logger().info(
                'zero-bias calibration DISABLED (bias_calib=false): '
                'angular_velocity.z passed through unmodified'
            )

    def _step_calibration(self, msg: Imu) -> None:
        """在标定窗口内累积 angular_velocity.z 样本，窗口结束即判决。

        时间基准用消息头里的仿真时间戳，不用墙钟：Gazebo 的实时因子不恒为 1，
        墙钟 5 s 在仿真里可能是 3 s 也可能是 8 s，而下游 ekf.yaml 用 use_sim_time，
        只有按仿真时间计的窗口才与融合周期同量纲。
        计时起点取首帧到达时刻而不是节点创建时刻：节点可能先于 Gazebo 起来，
        若从创建算起，5 s 延迟会在没有任何数据的空窗里耗尽，窗口反而正好罩住
        spawn 落地振荡，标定必然不可信。
        """
        t = Time.from_msg(msg.header.stamp)
        if self._t_first is None:
            self._t_first = t
        elapsed = (t - self._t_first).nanoseconds * 1e-9
        if elapsed < 0.0:
            # Gazebo 重置会让仿真钟回退，此时旧窗口已失效，重新开始。
            self._t_first = t
            self._calib_samples = []
            return
        if elapsed < self._calib_start_delay:
            return
        self._calib_samples.append(msg.angular_velocity.z)
        if elapsed < self._calib_start_delay + self._calib_window:
            return
        self._finish_calibration()

    def _finish_calibration(self) -> None:
        """判决零偏估计。判为不可信时 fail fast：打 ERROR、抛异常、进程非零退出。

        为什么不可信必须退出而不是「不扣偏置继续跑」（2026-11-29 12:06 裁决）：
          若标定失败后仍发布未扣除的 /imu/fixed，EKF 会照常融合，数据看起来
          完全正常，但实际等于没接 IMU 的那一组。这种「标签写着 B、数据其实是 A」
          的静默退化比直接报错危险得多，因为它在结果里看不出来。
          代价：Gazebo 已在跑时节点会退出，需要人工排查后重启；这是刻意的。
        为什么窗口内 stdev 超限即判不可信：若车在动，中位数减掉的是真实转速。
          车以 0.5 rad/s 匀速旋转时，扣掉它会引入 0.5 rad/s = 28.6 deg/s 的误差，
          是 1 deg/s 偏置的 28 倍，方向与修正相反。
        阈值取静止基线 1.0866e-3 的 2 倍 = 2.1732e-3，两侧区分度：
          上界侧——静置多次取样 stdev 落在 1.0866e-3 至 1.2547e-3，
            上界 1.2547e-3 / 1.0866e-3 = 1.1547，即仅超基线 15.5%，
            再算上落地振荡期（窗口自首帧到达后 5 s 起算），实测一次 n=151
            的窗口 stdev = 1.4989e-3 = 1.38 倍基线，仍低于 2 倍；
          [2026-11-29 13:31 更正：上面的上界数字被真实 B 组启动实测超过]
            实测 ekf_test.launch.py 冷启动一轮，标定窗口 n=151 的
            stdev = 1.7386e-3 = 1.60 倍基线（1.7386e-3 / 1.0866e-3），
            高于上文记录的 1.4989e-3。原文「最坏 1.38 倍」的判断不成立，
            保留作负结果。
            余量重算：limit / 实测 = 2.1732e-3 / 1.7386e-3 = 1.25 倍，
              而静置基线本身在 1.0866e-3~1.2547e-3 间有 ±15% 的轮次波动，
              若启动窗口再高 25% 即触及 limit，标定判失败、on_exit=Shutdown
              令整场（含 Gazebo）退出。这是演示场景下的真实脆性，不是理论风险。
            为什么先不改阈值：调高会牺牲「变速运动」这条区分度（见下），
              调低则更容易误判失败；取 2 倍仍是当前唯一有依据的折中。
              若后续 B 组再出现一次「stdev 逼近 limit」，须重新裁决阈值，
              备选是加大 calib_start_delay 让窗口避开落地振荡残余，
              但该做法受「窗口须早于首条 cmd_vel」约束，需先确认巡逻启动时刻。
          下界侧——一旦出现加速/减速，窗口内转速本身在变，stdev 由转速变化幅度
            主导而非噪声主导，会成倍上升。故 2 倍这条线对「变速运动」有区分度。
        本判据的盲区（必须写明，否则会被当成万能保护）：**匀速旋转检测不到**。
          匀速时 angular_velocity.z 的 stdev 与静止时几乎相同（方差只来自噪声），
          中位数却整体偏移到 0.5 rad/s，stdev 判据不会触发。
          兜底不靠 stdev，靠两条：①标定窗口起点取首帧到达后 5 s，本意是赶在
            巡逻节点发布 cmd_vel 之前。该时序目前是**设计假设**，首次 B 组跑通
            时须确认窗口内 `/cmd_vel` 无非零角速度，否则这条兜底不成立；
          ②若仍被匀速污染，OK 日志里的 bias_z 会是 0.5 rad/s 量级（28.6 deg/s），
            与 1 deg/s 的预期差 28 倍，人一眼可辨，不会静默通过。
          改小到 1.0 倍的后果：正常静置也会被判失败，节点反复退出；
          改大到 5.0 倍的后果：1.38 倍基线的正常落地振荡不会被抓，
            而 2~5 倍区间的变速运动也会漏过，等于放弃这条判据。
        【2026-11-29 12:33 更正：一处「无出处」判定错误，留痕不删】
          本段原先还引过「车体 y 轴静止时 stdev 达 1.5559e-2」，我依据
          「全仓仅此一处、STATUS 检索无命中」判定其为无出处数字并删除。
          该判定错误：STATUS.md 的 2026-11-28 21:57 条目明确记有三轴静置
          stdev  x=4.6569e-2、y=1.5559e-2、z=1.0866e-3，1.5559e-2 即其中
          的 y 轴值，有出处。
          错在哪一步：错在检索方式，不在检索结论——只搜了数值本身，没搜
            量级/科学记数变体（如 1.55e-2、0.01556），也未按时间段通读。
          删除动作本身无害：y 轴不参与 imu0_config 的任何一位，删与不删对
            融合结果零影响；但「无出处」这个判断必须更正，否则下次同样的
            检索方式可能删掉真实参与计算的数据。
          与旧推理的关键差异：旧推理默认「grep 无命中 = 无出处」；新推理
            要求「按时间段通读 + 数值与量级双形式检索」仍无命中，才可判无出处。
          本段上文替换后的证据（静置 1.0866e-3~1.2547e-3、n=151 窗口
            1.4989e-3）不受此更正影响，仍然成立——它们取自 z 轴，是判据实际
            使用的量。
        """
        n = len(self._calib_samples)
        limit = 2.0 * 1.0866e-3
        if n < 30:
            self._calib_samples = []
            self._calib_state = 'failed'
            raise CalibrationFailed(
                'only %d samples in window (need >= 30); /imu likely not '
                'publishing yet or rate too low' % n)
        bias = statistics.median(self._calib_samples)
        sd = statistics.stdev(self._calib_samples)
        self._calib_samples = []
        if sd > limit:
            self._calib_state = 'failed'
            raise CalibrationFailed(
                'window stdev=%.4e rad/s exceeds limit=%.4e (2x still baseline '
                '1.0866e-3) -> robot was NOT still. Estimate bias_z=%.4e rad/s '
                '(%.3f deg/s) from n=%d'
                % (sd, limit, bias, bias * 57.2958, n))
        self._bias_z = bias
        self._calib_state = 'done'
        self.get_logger().info(
            'zero-bias calibration OK: bias_z=%.4e rad/s (%.3f deg/s), '
            'n=%d, stdev=%.4e (limit %.4e) -> subtracted from angular_velocity.z'
            % (bias, bias * 57.2958, n, sd, limit)
        )

    def _on_imu(self, msg: Imu) -> None:
        # 首帧打印上游协方差，用来在运行时确认上游到底填了什么值。
        # 为什么不用 strings 查 .so 代替这一步：字段名不一定进二进制，查不到
        # 不能证明不填；且静态符号只能说明「可能」，运行时读到的值才是证据
        # （2026-11-29 实测确认插件确实会按 SDF stddev 填方差）。
        if self._seen == 0:
            self.get_logger().info(
                'upstream covariance: orient=%.3g ang=%.3g lin=%.3g'
                % (msg.orientation_covariance[0],
                   msg.angular_velocity_covariance[0],
                   msg.linear_acceleration_covariance[0]))
        self._seen += 1

        # 首帧记录上游协方差与本节点将采用的值：上游来自插件按 SDF stddev 算出的
        # NoiseVariance（只含配置白噪声），不含接触求解器带来的物理抖动，两者必然不等。
        # 打这行日志是为了让「覆盖」这件事在运行时可见，避免日后有人只看到结果正常
        # 却不知道 R 被换过（静默覆盖正是本项目反复踩的那类坑）。
        if self._seen == 1:
            up = msg.angular_velocity_covariance[0]
            if up > 0.0:
                self.get_logger().warn(
                    'gyro variance: upstream(SDF)=%.3e measured=%.3e ratio=%.2fx '
                    '-> %s'
                    % (up, self._gyro_cov[0], self._gyro_cov[0] / up,
                       'KEEPING upstream (use_upstream_cov=true)'
                       if self._use_upstream_cov else 'OVERRIDING with measured'))
                # 上游方差与假设的 SDF 配置值不符，说明 xacro 里的 imu_gyro_stddev
                # 被改过而本节点的参数没跟。此时「实测覆盖」仍然正确（它不依赖
                # 配置值），但两个常量已经脱钩，必须报出来，否则注释里的换算会
                # 慢慢变成没人能对上的历史数字。
                sdf_var = self._gyro_stddev_sdf ** 2
                if abs(up - sdf_var) > 0.05 * sdf_var:
                    self.get_logger().warn(
                        'upstream variance %.3e differs >5%% from assumed SDF '
                        'stddev %.3e squared (%.3e): xacro imu_gyro_stddev changed? '
                        'update gyro_stddev param to keep the derivation honest'
                        % (up, self._gyro_stddev_sdf, sdf_var))
            else:
                self.get_logger().warn(
                    'upstream gyro variance is 0 (plugin not filling it); '
                    'using measured %.3e' % self._gyro_cov[0])

        if self._calib_state == 'pending':
            self._step_calibration(msg)

        # 标定未判决前不发布：1 deg/s 的偏置在 8 s 窗口里会累积约 8 deg，这段偏差
        # 一旦进入 EKF 就成为初始航向误差并持续污染整轮。这是短暂的、有日志预告的
        # 空窗，与「标定失败后静默不发」不同——后者会让 B 组静默退化成 A 组，
        # 故失败一律 fail fast 退出，见 _finish_calibration。
        if self._calib_state == 'pending':
            if not self._hold_logged:
                self._hold_logged = True
                self.get_logger().info(
                    'holding /imu/fixed until zero-bias calibration decides '
                    '(expected ~%.1fs of sim time)'
                    % (self._calib_start_delay + self._calib_window)
                )
            return

        # 新建消息而不是就地改：msg 可能与其它订阅者共享，就地改写会让
        # 同一帧在不同订阅者手里出现不同内容。
        out = Imu()
        # 时间戳必须原样继承，不能用 now()。原因：ekf.yaml 的 sensor_timeout
        # 是拿消息时间戳与融合时钟相减，use_sim_time 下两者都是仿真钟；
        # 若在这里打墙钟，差值会变成一个巨大的数，该传感器被判定超时、整体丢弃。
        out.header = msg.header
        out.orientation = msg.orientation
        out.angular_velocity = msg.angular_velocity
        out.linear_acceleration = msg.linear_acceleration

        # 零偏只扣 angular_velocity.z：imu0_config 里 x/y 不参与融合，动它们
        # 只会扩大改动面而不改变结果；且 x/y 的静止均值受车体姿态影响
        # （实测 y 轴静止偏置约 -0.006 rad/s），按 z 的估计扣过去反而是错的。
        if self._calib_state == 'done':
            out.angular_velocity.z = msg.angular_velocity.z - self._bias_z

        # 列表赋值而非引用，避免与上游消息共享同一 list 对象。
        out.orientation_covariance = list(msg.orientation_covariance)
        out.orientation_covariance[0] = self._orientation_cov0

        # 协方差：默认用实测方差覆盖（理由见参数处推导）。use_upstream_cov=true 时
        # 透传上游，但仍要求上游非零——若上游是 0 则退回本节点值，否则 R=0 会让
        # K 退化为 1，那才是真正需要防的那种「噪声被当完美测量」。
        upstream_ok = (self._use_upstream_cov
                       and msg.angular_velocity_covariance[0] > 0.0)
        if upstream_ok:
            out.angular_velocity_covariance = list(msg.angular_velocity_covariance)
            out.linear_acceleration_covariance = list(msg.linear_acceleration_covariance)
        else:
            out.angular_velocity_covariance = list(self._gyro_cov)
            out.linear_acceleration_covariance = list(self._accel_cov)

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuCovarianceFix()
    exit_code = 0
    try:
        rclpy.spin(node)
    except CalibrationFailed as exc:
        # fail fast：标定不可信时不能继续跑。若这里只是打日志然后照常发布，
        # 下游 EKF 会融合一组「未扣偏置」的数据，结果与不接 IMU 的那组等价，
        # 但实验标签仍写着已接 IMU，属数据污染。故直接非零退出，让失败可见。
        node.get_logger().fatal(
            'zero-bias calibration FAILED, shutting down: %s' % exc)
        exit_code = 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if exit_code:
        sys.exit(exit_code)


if __name__ == '__main__':
    main()