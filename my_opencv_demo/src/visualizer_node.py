import rclpy
from rclpy.node import Node
import numpy as np
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, Quaternion, Vector3
from builtin_interfaces.msg import Duration

def get_quaternion_from_vectors(v_from, v_to):
    """2つのベクトル間の回転を表すクォータニオンを計算する"""
    v_from = v_from / np.linalg.norm(v_from)
    v_to = v_to / np.linalg.norm(v_to)
    
    axis = np.cross(v_from, v_to)
    angle = np.arccos(np.dot(v_from, v_to))
    
    # ベクトルがほぼ平行な場合の処理
    if np.isclose(angle, 0.0):
        return Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    
    axis = axis / np.linalg.norm(axis)
    
    q = Quaternion()
    q.x = axis[0] * np.sin(angle / 2)
    q.y = axis[1] * np.sin(angle / 2)
    q.z = axis[2] * np.sin(angle / 2)
    q.w = np.cos(angle / 2)
    return q


class FloorVisualizerNode(Node):
    def __init__(self):
        super().__init__('floor_visualizer_node')
        
        # --- 📌 ここに計測した8点の座標を入力してください ---
        self.points = np.array([
            [1.0, 2.0, 0.1],
            [3.0, 2.0, 0.0],
            [1.0, 4.0, -0.1],
            [3.0, 4.0, 0.05],
            [5.0, 1.0, 0.2],
            [7.0, 1.0, 0.1],
            [5.0, 3.0, 0.0],
            [7.0, 3.0, 0.15]
        ])
        
        # マーカーを配信するパブリッシャー
        self.marker_pub = self.create_publisher(Marker, 'floor_markers', 10)
        
        # 1秒ごとにマーカーを配信するためのタイマー
        self.timer = self.create_timer(1.0, self.publish_markers)

        self.get_logger().info('床平面可視化ノードを起動しました。/floor_markers にマーカーを配信します。')

    def publish_markers(self):
        # 平面の中心（重心）と法線ベクトルを計算
        centroid, normal_vector = self.fit_plane_to_points()

        # RViz2用のマーカーを作成して配信
        plane_marker = self.create_plane_marker(centroid, normal_vector)
        normal_vector_marker = self.create_normal_vector_marker(centroid, normal_vector)
        
        self.marker_pub.publish(plane_marker)
        self.marker_pub.publish(normal_vector_marker)
    
    def fit_plane_to_points(self):
        """特異値分解(SVD)を用いて、点群に最もフィットする平面を計算する"""
        centroid = np.mean(self.points, axis=0) # 点群の中心（重心）
        centered_points = self.points - centroid
        u, s, vh = np.linalg.svd(centered_points)
        normal_vector = vh[-1] # 法線ベクトルは最小特異値に対応する右特異ベクトル
        
        # 法線ベクトルの向きを+Z方向（上向き）にそろえる
        if normal_vector[2] < 0:
            normal_vector *= -1
            
        self.get_logger().info(f"計算された重心: {centroid.round(3)}")
        self.get_logger().info(f"計算された法線ベクトル: {normal_vector.round(3)}")

        return centroid, normal_vector

    def create_plane_marker(self, centroid, normal_vector):
        """床平面を表すCUBEマーカーを作成"""
        marker = Marker()
        marker.header.frame_id = "world" # 基準座標系
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "floor_plane"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position = Point(x=centroid[0], y=centroid[1], z=centroid[2])
        
        # CUBEの向きを平面の法線に合わせる
        q = get_quaternion_from_vectors(np.array([0.0, 0.0, 1.0]), normal_vector)
        marker.pose.orientation = q
        
        marker.scale = Vector3(x=2.0, y=2.0, z=0.01) # 大きくて薄い立方体
        marker.color.r = 0.5
        marker.color.g = 0.5
        marker.color.b = 0.5
        marker.color.a = 0.7 # 半透明
        marker.lifetime = Duration(sec=2)
        return marker

    def create_normal_vector_marker(self, centroid, normal_vector):
        """法線ベクトルを表すARROWマーカーを作成"""
        marker = Marker()
        marker.header.frame_id = "world"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "floor_plane"
        marker.id = 1
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        
        # 矢印の始点と終点
        start_point = Point(x=centroid[0], y=centroid[1], z=centroid[2])
        end_point = Point(
            x=centroid[0] + normal_vector[0] * 0.5, # 長さ0.5mの矢印
            y=centroid[1] + normal_vector[1] * 0.5,
            z=centroid[2] + normal_vector[2] * 0.5
        )
        marker.points = [start_point, end_point]
        
        marker.scale = Vector3(x=0.02, y=0.04, z=0.1)
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.lifetime = Duration(sec=2)
        return marker


def main(args=None):
    rclpy.init(args=args)
    node = FloorVisualizerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()