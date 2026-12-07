std_msgs/Header header
uint8 current_floor
float32 lambda_min              # Smallest eigenvalue of translational Hessian H_tt
float32 degeneracy_ratio        # kappa_deg = lambda_2 / (lambda_1 + eps)
bool is_degenerate              # True along featureless 60 m corridor
float32 scan_inlier_ratio       # Fraction of LiDAR rays matching static map [0..1]
float32 nis_odom_loc            # Normalized Innovation Squared on SE(2)
float32 lidar_occlusion_ratio   # Fraction of occluded / NaN rays [0..1]
float64[9] adaptive_cov_2d      # Anisotropic 3x3 covariance matrix (row-major)
