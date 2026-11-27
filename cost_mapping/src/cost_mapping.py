'''
Code to calculate the costmap for a ply file. Write it with the following signature:

def cost_map(<your args>) -> numpy.ndarray:
    """
    Calculate the costmap for a ply file.
    Args:
        <your args>
    Returns:
        numpy.ndarray: The costmap image for the ply file.
    """
Your code must return a 2D image and should be plottable with matplotlib.
'''
import open3d as o3d
import numpy as np
from scipy.spatial import KDTree
import yaml, os

# 1: p <- numpy_points (also loading pcd)
dir_path = os.path.dirname(__file__)
cfg = os.path.abspath(os.path.join(dir_path, '..', 'config', 'params.yaml'))
params = yaml.safe_load(open(cfg))
cloud_path = params['point_cloud_path']
if not os.path.isabs(cloud_path):
    cloud_path = os.path.abspath(os.path.join(dir_path,'..',cloud_path))

# 2: low <- elevation_min_thresh
low = params['elevation_thres_min']
# 3: high <- elevation_max_thresh
high = params['elevation_thres_max']


neighbors_count = params['nearest_neighbors']


def cost_map() -> np.ndarray:
    # load point cloud and points array (p)
    pcd = o3d.io.read_point_cloud(cloud_path)
    p = np.asarray(pcd.points)

    # 4: pcd_filtered <- filterElevation(p, low, high)
    #remove points with z outside [low, high]
    mask = (p[:,2] >= low) & (p[:,2] <= high)
    p = p[mask]

    # 5: T <- createTree(pcd_filtered)
    T = KDTree(p[:,:2])

    # 6: cost <- {}
    cost_vals = []
    coords = []

    # 7: for each p in pcd_filtered do
    for pt in p:
        # 8: neighbors <- T.get_neighbors(pt, N)
        dist, idxs = T.query(pt[:2], k=neighbors_count)
        neighbors = p[idxs]
        grad_mags = []
        # 9-10: for each n in neighbors do
        for n in neighbors:
            # 11: x_grad <- (n.z - p.z)/(n.x - p.x)
            # 12: y_grad <- (n.z - p.z)/(n.y - p.y)
            dz = n[2] - pt[2]
            dx = n[0] - pt[0] + 1e-6
            dy = n[1] - pt[1] + 1e-6
            x_grad = dz/dx
            y_grad = dz/dy
            # 13: magnitude <- sqrt(x_grad^2 + y_grad^2)
            mag = np.sqrt(x_grad**2 + y_grad**2)
            grad_mags.append(mag)
        # 16: cost <- cost U {median(gradient)}
        cost_vals.append(np.median(grad_mags))
        coords.append(pt[:2])

    # 18: return normalize(cost)
    costs = np.array(cost_vals)
    # normalize to [0,1]
    costs = (costs - costs.min()) / (costs.max() - costs.min())

    #here I'm mapping
    coords = np.array(coords)
    min_xy, max_xy = coords.min(0), coords.max(0)
    dx, dy = max_xy - min_xy
    max_px = 500
    if dx >= dy:
        w, h = max_px, int(max_px*dy/dx)
    else:
        h, w = max_px, int(max_px*dx/dy)
    img = np.zeros((h, w), dtype=float)
    for (x,y), c in zip(coords, costs):
        ix = int((x-min_xy[0]) / dx * (w-1))
        iy = int((y-min_xy[1]) / dy * (h-1))
        img[h-1-iy, ix] = c
    return img

if __name__ == '__main__':
    import matplotlib.pyplot as plt
    im = cost_map()
    #plt.figure(figsize=(10, 8))
    plt.imshow(im, cmap='viridis', aspect='auto') # while checking for xyz.pcd remove the aspect
    plt.title('cost_mapping')
    plt.colorbar()
    plt.show()
