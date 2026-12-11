import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation as R
import json

# Table plane at z = 0, cylinder radius 0.02 m, height 0.04 m, centred at (0.20, 0, 0)
table = np.random.uniform([-0.1, -0.2, 0.0], [0.4, 0.2, 0.0], size=(5000, 3))
theta1 = np.random.uniform(0, 2 * np.pi, 1000)
theta2 = np.random.uniform(0, 2 * np.pi, 1000)
h1 = np.random.uniform(0, 0.04, 1000)
h2 = np.random.uniform(0, 0.06, 1000)
cyl1 = np.stack([0.20 + 0.02 * np.cos(theta1), 0.02 * np.sin(theta1), h1], axis=1)
cyl2 = np.stack([0.30 + 0.02 * np.cos(theta2), 0.02 * np.sin(theta2), h2], axis=1)
cyl = np.vstack([cyl1, cyl2])# 3. Centre of the object

pcd = o3d.geometry.PointCloud()
pcd.points = o3d.utility.Vector3dVector(np.vstack([table, cyl]))

# 1. Remove the table plane (RANSAC)
_, inliers = pcd.segment_plane(distance_threshold=0.00005, ransac_n=3, num_iterations=500)
objects = pcd.select_by_index(inliers, invert=True)

# 2. Cluster what is left, keep the biggest cluster
labels = np.array(objects.cluster_dbscan(eps=0.03, min_points=10))
biggest = np.argmax(np.bincount(labels[labels >= 0]))
obj = objects.select_by_index(np.where(labels == biggest)[0])



centres = []
for k in range(labels.max() + 1):
    idx = np.where(labels == k)[0]
    c = objects.select_by_index(idx).get_center()
    centres.append((np.linalg.norm(c[:2]), k))   # horizontal distance from base

_, nearest = min(centres)
obj = objects.select_by_index(np.where(labels == nearest)[0])
print("chosen centre:", obj.get_center())
o3d.io.write_point_cloud("object.ply", obj)

pts = np.asarray(obj.points)
center_xy = pts[:, :2].mean(axis = 0)
top_z = pts[:, 2].max()
print("grasp point: ", center_xy[0],center_xy[1], top_z)

grasp_x, grasp_y = center_xy
grasp_z = top_z + 0.01          # 1 cm above the top, so the fingers wrap the cylinder

candidates = []
for deg in [0, 45, 90, 135]:
    # Tool points down (180 deg about x), then rotated about z by deg
    q = (R.from_euler("z", deg, degrees=True) * R.from_euler("x", 180, degrees=True)).as_quat()
    candidates.append((grasp_x, grasp_y, grasp_z, q))

for c in candidates:
    print(c)

    '''(0.2003391352053227, -4.981014718769095e-05, 0.04998427502723856, array([1.000000e+00, 0.000000e+00, 0.000000e+00, 6.123234e-17]))
(0.2003391352053227, -4.981014718769095e-05, 0.04998427502723856, array([9.23879533e-01, 3.82683432e-01, 2.34326020e-17, 5.65713056e-17]))
(0.2003391352053227, -4.981014718769095e-05, 0.04998427502723856, array([7.07106781e-01, 7.07106781e-01, 4.32978028e-17, 4.32978028e-17]))
(0.2003391352053227, -4.981014718769095e-05, 0.04998427502723856, array([3.82683432e-01, 9.23879533e-01, 5.65713056e-17, 2.34326020e-17]))
'''




pts = np.asarray(obj.points)
data = {
    "pc": pts.tolist(),
    "pc_color": [[128, 128, 128]] * len(pts),
}
with open("cylinder.json", "w") as f:
    json.dump(data, f)
print("wrote cylinder.json with", len(pts), "points")