import os # 路径与目录处理
from cv_bridge import CvBridge # 把mag的image转换为cv2的numpy 格式
import cv2 # 图片处理
from sensor_msgs.msg import Image
from rclpy.node import Node # 节点类
from tf2_ros import TransformListener,Buffer  # 坐标监听器
import rclpy
from patrol_interfaces.srv import CaptureImage
from datetime import datetime # 日期时间模块

class ImageCaptureNode(Node):
    def __init__(self):
        super().__init__('image_capture_node')

        # 图像处理相关
        # img_save_path 默认空字符串表示“未配置”，真实路径由 launch 从 config/paths.env
        # 的 PATROL_IMG_DIR 注入，脚本不再兜底任何硬编码路径。为什么不留 '~/...' 兜底：
        # 兜底会让脚本在未注入时静默写进另一处目录，与 config 脱节且难发现。
        # 为空时 record_img 直接报错返回，把“未配置”暴露成显式失败。
        self.declare_parameter('img_save_path','')
        self.img_save_path = self.get_parameter('img_save_path').value
        self.cv_bridge_ = CvBridge() # 图片格式转换器
        self.latest_img_ = None # 最新图片
        self.img_sub_ = self.create_subscription(Image,'/camera/image_raw',self.img_callback,10) # 图片订阅器
        self.buffer_ = Buffer()  # 坐标监听器-缓冲区
        self.listener_ = TransformListener(self.buffer_,self)  # 坐标监听器

        # 服务端
        self.save_img_ = self.create_service(CaptureImage,'capture_image',self.record_img)
        # 把图片赋予时间辍
        self.group_name_ = datetime.now().strftime('%Y%m%d_%H%M')

    def img_callback(self,msg):
        """
        图片回调函数
        """
        self.latest_img_ = msg # 最新图片
    def record_img(self,request,response):
        """
        保留最新100张图片,删除旧图片
        """
        save_dir = os.path.expanduser(self.img_save_path)
        if not save_dir:
            self.get_logger().error('img_save_path 未配置，无法确定保存位置')
            response.result = False
            return response
        # 只有目录已存在才统计并删除旧图：目录不存在时 os.scandir 会抛
        # FileNotFoundError，且首次运行本就没有旧图可删，直接跳过即可。
        # （原条件误写成 not isdir，导致首次运行目录未创建时必崩。）
        if os.path.isdir(save_dir):
            picture_amount = [e for e in os.scandir(save_dir)
                              if e.is_file() # 只统计文件-文件判定
                              and e.name.startswith('img_') # 只统计以 img_ 开头的文件
                              and e.name.endswith('.png')]  # 只统计 png 文件
            if len(picture_amount) >100:
                picture_amount.sort(key=lambda e:(e.stat().st_mtime, e.name))
                for e in picture_amount[:len(picture_amount)-90]:
                    os.remove(e.path)
        """
        功能：保存图片
        """
        if self.latest_img_ is not None:
            pose = self.get_current_pose()
            if pose is None:
                self.get_logger().warn('无法获取当前机器人位姿，无法保存图片')
                response.result = False
                return response # 返回响应
            save_dir = os.path.expanduser(self.img_save_path)
            os.makedirs(save_dir, exist_ok=True)
            if not save_dir.endswith('/'):
                save_dir += '/'
            cv_image = self.cv_bridge_.imgmsg_to_cv2(self.latest_img_) # 第二个参数可选，默认为bgr8
            # 新增时间辍-分组-一次运行的所有图片为一组
            if not cv2.imwrite(
                f'{save_dir}img_{self.group_name_}_{pose.translation.x:3.2f}_{pose.translation.y:3.2f}_{pose.translation.z:3.2f}.png',
                cv_image):
                self.get_logger().error(
                    f'图片写入失败：{save_dir}（目录可写={os.access(save_dir, os.W_OK)}）')
                response.result = False
                return response # 返回响应
            response.result = True
            return response # 返回响应
        else:
            self.get_logger().warn('当前没有图片，无法保存')
            response.result = False
            return response # 返回响应
    
    def get_current_pose(self):
        """
        获取当前机器人位姿
        """
        max_retries = 5 # 最大重试次数
        for i in range(max_retries):
            try:
                result = self.buffer_.lookup_transform('map', 'base_footprint',
                                                        rclpy.time.Time(seconds=0.0),
                                                        rclpy.time.Duration(seconds=1.0))
                transform = result.transform
                self.get_logger().info(f'平移：{transform.translation}')
                return transform
            except Exception as e:
                self.get_logger().info(f'获取坐标换失败：{str(e)}')
        self.get_logger().error('获取坐标换失败，请检查导航是否正常')
        return None
def main():
    rclpy.init()
    node = ImageCaptureNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()