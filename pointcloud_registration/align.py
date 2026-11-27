import open3d as o3d
import numpy as np
import argparse

def load_point_cloud(file_path):
    return o3d.io.read_point_cloud(file_path)

def calculate_voxel_size(source, target):
    source_bbox = source.get_axis_aligned_bounding_box()
    source_min = source_bbox.get_min_bound()
    source_max = source_bbox.get_max_bound()
    source_dimensions = source_max - source_min
    source_length = source_dimensions[0]
    source_width = source_dimensions[1]
    source_height = source_dimensions[2]
    source_max_dim = max(source_length, source_width, source_height)
    target_bbox = target.get_axis_aligned_bounding_box()
    target_min = target_bbox.get_min_bound()
    target_max = target_bbox.get_max_bound()
    target_dimensions = target_max - target_min
    target_length = target_dimensions[0]
    target_width = target_dimensions[1]
    target_height = target_dimensions[2]
    target_max_dim = max(target_length, target_width, target_height)
    voxel_size = max(source_max_dim, target_max_dim) * 0.01
    return voxel_size

def downsample_point_cloud(point_cloud, voxel_size):
    return point_cloud.voxel_down_sample(voxel_size)

def estimate_point_cloud_normals(point_cloud, voxel_size):
    point_cloud.estimate_normals(
        search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_size * 2, max_nn=30)
    )

def compute_fpfh_features(point_cloud, voxel_size):
    search_radius = voxel_size * 5
    return o3d.pipelines.registration.compute_fpfh_feature(
        point_cloud, 
        o3d.geometry.KDTreeSearchParamHybrid(radius=search_radius, max_nn=100)
    )

def perform_ransac_registration(source, target, source_features, target_features, voxel_size):
    distance_threshold = voxel_size * 0.8
    transformation_estimation = o3d.pipelines.registration.TransformationEstimationPointToPoint(False)
    edge_length_checker = o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9)
    distance_checker = o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(distance_threshold)
    convergence_criteria = o3d.pipelines.registration.RANSACConvergenceCriteria(
        max_iteration=500000, 
        confidence=0.9999
    )
    result = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        source, 
        target, 
        source_features, 
        target_features, 
        mutual_filter=True, 
        max_correspondence_distance=distance_threshold, 
        estimation_method=transformation_estimation, 
        ransac_n=3, 
        checkers=[edge_length_checker, distance_checker], 
        criteria=convergence_criteria
    )
    return result.transformation

def perform_icp_registration(source, target, initial_transformation, voxel_size):
    distance_threshold = voxel_size * 0.2
    transformation_estimation = o3d.pipelines.registration.TransformationEstimationPointToPlane()
    convergence_criteria = o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=1000)
    result = o3d.pipelines.registration.registration_icp(
        source, 
        target, 
        distance_threshold, 
        initial_transformation, 
        transformation_estimation, 
        convergence_criteria
    )
    return result.transformation

def align_point_clouds(source_path, target_path, output_path):
    source = load_point_cloud(source_path)
    target = load_point_cloud(target_path)
    voxel_size = calculate_voxel_size(source, target)
    source_downsampled = downsample_point_cloud(source, voxel_size)
    target_downsampled = downsample_point_cloud(target, voxel_size)
    estimate_point_cloud_normals(source_downsampled, voxel_size)
    estimate_point_cloud_normals(target_downsampled, voxel_size)
    source_features = compute_fpfh_features(source_downsampled, voxel_size)
    target_features = compute_fpfh_features(target_downsampled, voxel_size)
    initial_transformation = perform_ransac_registration(
        source_downsampled, 
        target_downsampled, 
        source_features, 
        target_features, 
        voxel_size
    )
    final_transformation = perform_icp_registration(
        source_downsampled, 
        target_downsampled, 
        initial_transformation, 
        voxel_size
    )
    source.transform(final_transformation)
    o3d.io.write_point_cloud(output_path, source)

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Align two point clouds.")
    parser.add_argument("--source", required=True, help="Source point cloud file.")
    parser.add_argument("--target", required=True, help="Target point cloud file.")
    parser.add_argument("--output", required=True, help="Output file for aligned point cloud.")
    args = parser.parse_args()
    align_point_clouds(args.source, args.target, args.output)