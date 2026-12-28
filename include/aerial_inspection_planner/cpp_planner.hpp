#pragma once
#include <algorithm>
#include <Eigen/Dense>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "nav_msgs/msg/path.hpp"
#include "aerial_inspection_planner/bvh.hpp"
#include "aerial_inspection_planner/esdf_grid.hpp"
#include "aerial_inspection_planner/voxel_surface.hpp"
#include "tsp_solvers/ortools.hpp"

class InspectionPlanner : public rclcpp::Node
{
public:
	InspectionPlanner();
	~InspectionPlanner(){
		RCLCPP_INFO(this->get_logger(), "cpp_planner node destructor called");
	}
	void plan();
	

private:
	rclcpp::TimerBase::SharedPtr timer_;
	rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr mesh_publisher_;
	rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr mesh_colored_as_views_;
	rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr mesh_colored_as_views_after_trim_;
	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr final_path_publisher_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr all_vps_publisher_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr vps_redundancy_publisher_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr vps_after_trim_;
	
	// Set by ros param config
	bool visualize_mesh_; 
	double distance_from_surface_; 
	double min_height_;
	double max_height_;
	size_t min_view_redundancy_;
    double max_incidence_angle_;
    double max_view_distance_;
	double min_distance_;
	double camera_half_fov_;
	std::string planner_type_;
	std::string tsp_method_;
	double tsp_solver_allowed_time_;
	std::string mesh_name_;
	std::string esdf_name_;
	double rviz_scale_;
	bool export_to_yaml_;
	std::string dump_dir_;   // 非空时把表面体素/候选视点/可见性边/选点结果落盘（供离线分析，默认关闭）
	// 候选视点生成模式（Feature Flag）："voxel" = v1 全量逐体素；"sv_gapfill" = 自适应 SV 主池 + 缺口补采
	std::string candidate_mode_;
	double sv_radius_scale_;   // 当 sv_radius_m <= 0 时按画幅宽度的比例自适应计算 R_sv
	double sv_radius_m_;       // > 0 时显式指定超体素种子半径 (m)
	double sv_max_angle_deg_;  // <= 0 时自动取 clamp(min(max_inc, 45), 20, 45)
	double sv_alpha_;
	double sv_gamma_;
	bool sv_gap_fill_;         // 是否对 SV 主池未覆盖的 0.1m 体素回退三级 make_viewpoint_pose 补采
	bool sv_gap_oblique_;      // 仅对法向补采仍失败的盲区体素尝试入射角锥内斜视救回
	double sv_dedup_pos_m_;
	double sv_dedup_ang_deg_;

	std::unique_ptr<std::vector<mesh_utils::Triangle>> mesh; // triangle mesh
	EsdfGrid esdf_;                                          // 有符号距离场
	VoxelSurface voxel_surface_;                             // 外表面体素集（覆盖目标）
	bool voxel_coverage_ = true;                             // true = 体素口径，false = 旧三角面口径
	bool voxel_mode_ = false;                                // ESDF + 体素表可用
	int target_count_ = 0;                                   // 覆盖目标总数（体素或三角面）
	std::vector<Eigen::Vector3f> vp_positions;
	std::vector<Eigen::Vector3f> vp_orientation_vec; 
	std::vector<Eigen::Vector3f> mesh_surface_normals;
    std::vector<std::vector<int>> mesh_to_vp_map;
	std::vector<std::vector<int>> vp_to_mesh_map;
	std::vector<bool> vp_keep;
	std::vector<int> final_path;
	
	bool mesh_to_iterative_vps();
	bool mesh_to_greedy_vps();
	bool solve_tsp();
	visualization_msgs::msg::Marker create_mesh_visualization_msg(bool color_as_redundancy);
	visualization_msgs::msg::Marker create_voxel_visualization_msg(bool color_as_redundancy);
	visualization_msgs::msg::MarkerArray create_vps_visualization_msg(bool color_as_redundancy);
	nav_msgs::msg::Path create_path_msg();
	void determine_visibility(bool save_mesh_to_vp_map);
	bool create_vps_for_all_triangles();
	// —— 体素口径 ——
	bool create_vps_for_all_voxels();
	bool create_vps_sv_pool(int &n_sv_out, int &n_raw_vps_out);
	// 为一个表面体素求可用位姿：基准 → 径向缩短 → 沿 ∇sdf 横向挪。kind: 0=基准 1=径向 2=横向
	bool make_viewpoint_pose(const Eigen::Vector3f &p, const Eigen::Vector3f &n,
	                         Eigen::Vector3f &c_out, Eigen::Vector3f &axis_out, int &kind) const;
	bool make_oblique_viewpoint_pose(const Eigen::Vector3f &p, const Eigen::Vector3f &n,
	                                 Eigen::Vector3f &c_out, Eigen::Vector3f &axis_out) const;
	void determine_visibility_voxels(bool save_voxel_to_vp_map);
	void compute_visibility_range(size_t vp_start, size_t vp_end, bool save_voxel_to_vp_map,
	                              long long &tested_out, long long &gated_out, long long &edges_out);
	bool greedy_select_voxels(double &coverage_out);
	bool is_collision(int vp_i, int vp_j) const;
	bool is_collision(Eigen::Vector3f point) const;
	// 视线是否被机体挡住：from -> to 沿射线的首个实体命中（ESDF 步进，与三角面数无关）
	bool is_occluded(const Eigen::Vector3f &from, const Eigen::Vector3f &to, int skip_face = -1) const;
	void export_to_yaml();
	void dump_plan_data();
};