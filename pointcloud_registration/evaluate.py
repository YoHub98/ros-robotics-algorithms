import argparse
import os
import open3d as o3d
import numpy as np
from scipy.spatial import KDTree

def chamfer_distance(candidate_path, reference_path) -> float:
    '''
    Args
    candidate_path: str, path to the candidate ply file
    reference_path: str, path to the reference ply file
    '''
    distance = 0.0

    cand = o3d.io.read_point_cloud(candidate_path)
    ref = o3d.io.read_point_cloud(reference_path)

    cand_pts = np.asarray(cand.points)
    ref_pts = np.asarray(ref.points)

    ref_tree = KDTree(ref_pts)
    dist_c_to_r, _ = ref_tree.query(cand_pts, k=1)
    sum_c = np.sum(dist_c_to_r ** 2)

    cand_tree = KDTree(cand_pts)
    dist_r_to_c, _ = cand_tree.query(ref_pts, k=1)
    sum_r = np.sum(dist_r_to_c ** 2)

    total_pts = len(cand_pts) + len(ref_pts)
    distance = (sum_c + sum_r)
    f_str = f"Chamfer distance: {distance}"
    print(f_str)

    return distance

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--candidate', required=True, help='Path to the candidate point cloud file.')
    parser.add_argument('--reference', required=True, help='Path to the reference point cloud file.')
    args = parser.parse_args()
    
    candidate = args.candidate
    reference = args.reference
    chamfer_distance(candidate, reference)