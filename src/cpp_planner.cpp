#include <ament_index_cpp/get_package_share_directory.hpp>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numeric>
#include <queue>
#include <unordered_map>

#include "aerial_inspection_planner/cpp_planner.hpp"
#include "aerial_inspection_planner/mesh_utils.hpp"


InspectionPlanner::InspectionPlanner()
: Node("cpp_planner")
{
	mesh_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>("visualization_mesh", 10);
	all_vps_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("all_vps", 10);
	vps_redundancy_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("all_vps_redundancy", 10);
	mesh_colored_as_views_ = this->create_publisher<visualization_msgs::msg::Marker>("visualization_mesh_colored_as_views", 10);
	vps_after_trim_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("visualize_vps_after_trimmed", 10);
	mesh_colored_as_views_after_trim_ = this->create_publisher<visualization_msgs::msg::Marker>("visualization_mesh_colored_as_views_after_trimmed", 10);
	final_path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("inspection_path", 10);
	
	this->declare_parameter("visualize_mesh", true);
	this->declare_parameter("distance_from_surface", 4.0);
	this->declare_parameter("min_height", 0.3);
	this->declare_parameter("max_height", 999999.0);
	this->declare_parameter("min_view_redundancy", 2);
	this->declare_parameter("max_incidence_angle", 50.0);
	this->declare_parameter("max_view_distance", 10.0);
	this->declare_parameter("camera_half_fov", 55.0);
	this->declare_parameter("planner_type", "greedy");
	this->declare_parameter("min_distance", 1.5);
	this->declare_parameter("tsp_method", "greedy");
	this->declare_parameter("tsp_solver_allowed_time", 5.0);
	this->declare_parameter("mesh_name", "cargo_decimate");
	this->declare_parameter("esdf_name", "a320_esdf.bin");
	this->declare_parameter("voxel_coverage", true);
	this->declare_parameter("rviz_scale", 1.0);
	this->declare_parameter("export_to_yaml", false);
	this->declare_parameter("dump_dir", "");
	this->declare_parameter("candidate_mode", "voxel");
	this->declare_parameter("sv_radius_scale", 0.25);
	this->declare_parameter("sv_radius_m", 0.0);
	this->declare_parameter("sv_max_angle_deg", 0.0);
	this->declare_parameter("sv_alpha", 1.0);
	this->declare_parameter("sv_gamma", 4.0);
	this->declare_parameter("sv_gap_fill", true);
	this->declare_parameter("sv_gap_oblique", false);
	this->declare_parameter("sv_dedup_pos_m", 0.15);
	this->declare_parameter("sv_dedup_ang_deg", 5.0);
	get_parameter("visualize_mesh", visualize_mesh_);
	get_parameter("distance_from_surface", distance_from_surface_);
	get_parameter("min_height", min_height_);
	get_parameter("max_height", max_height_);
	get_parameter("min_view_redundancy", min_view_redundancy_);
	get_parameter("max_incidence_angle", max_incidence_angle_);
	get_parameter("max_view_distance", max_view_distance_);
	get_parameter("camera_half_fov", camera_half_fov_);
	get_parameter("planner_type", planner_type_);
	get_parameter("min_distance", min_distance_);
	get_parameter("tsp_method", tsp_method_);
	get_parameter("tsp_solver_allowed_time", tsp_solver_allowed_time_);
	get_parameter("mesh_name", mesh_name_);
	get_parameter("esdf_name", esdf_name_);
	get_parameter("voxel_coverage", voxel_coverage_);
	get_parameter("rviz_scale", rviz_scale_);
	get_parameter("export_to_yaml", export_to_yaml_);
	get_parameter("dump_dir", dump_dir_);
	get_parameter("candidate_mode", candidate_mode_);
	get_parameter("sv_radius_scale", sv_radius_scale_);
	get_parameter("sv_radius_m", sv_radius_m_);
	get_parameter("sv_max_angle_deg", sv_max_angle_deg_);
	get_parameter("sv_alpha", sv_alpha_);
	get_parameter("sv_gamma", sv_gamma_);
	get_parameter("sv_gap_fill", sv_gap_fill_);
	get_parameter("sv_gap_oblique", sv_gap_oblique_);
	get_parameter("sv_dedup_pos_m", sv_dedup_pos_m_);
	get_parameter("sv_dedup_ang_deg", sv_dedup_ang_deg_);
}

visualization_msgs::msg::Marker InspectionPlanner::create_voxel_visualization_msg(bool color_as_redundancy)
{
	visualization_msgs::msg::Marker marker;
	marker.header.frame_id = "map";
	marker.header.stamp = this->now();
	marker.ns = "cpp_planner";
	marker.id = 0;
	marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
	marker.action = visualization_msgs::msg::Marker::ADD;
	marker.pose.orientation.w = 1.0;
	const float s = static_cast<float>(esdf_.pitch());
	marker.scale.x = s;
	marker.scale.y = s;
	marker.scale.z = s;

	int max_count = 1;
	if (color_as_redundancy)
	{
		for (int i = 0; i < target_count_; ++i)
		{
			max_count = std::max(max_count, static_cast<int>(mesh_to_vp_map[i].size()));
		}
	}

	marker.points.reserve(target_count_);
	marker.colors.reserve(target_count_);
	for (int i = 0; i < target_count_; ++i)
	{
		const Eigen::Vector3f &p = voxel_surface_.position(i);
		geometry_msgs::msg::Point pt;
		pt.x = p.x();
		pt.y = p.y();
		pt.z = p.z();
		marker.points.push_back(pt);

		std_msgs::msg::ColorRGBA c;
		c.a = 1.0f;
		if (!color_as_redundancy)
		{
			c.r = 0.8f;
			c.g = 0.8f;
			c.b = 0.8f;
		}
		else
		{
			const int n = static_cast<int>(mesh_to_vp_map[i].size());
			if (n == 0)
			{
				c.r = 0.f;  // 未被任何视点看到：绿色，与原项目约定一致
				c.g = 1.f;
				c.b = 0.f;
			}
			else
			{
				const float t = static_cast<float>(std::min(n, max_count)) / static_cast<float>(max_count);
				c.r = t;            // 蓝 → 红：被看到的次数由少到多
				c.g = 0.f;
				c.b = 1.f - t;
			}
		}
		marker.colors.push_back(c);
	}
	return marker;
}

visualization_msgs::msg::Marker InspectionPlanner::create_mesh_visualization_msg(bool color_as_redundancy = false)
{
	if (voxel_mode_)
	{
		return this->create_voxel_visualization_msg(color_as_redundancy);
	}
	visualization_msgs::msg::Marker marker;
	std_msgs::msg::ColorRGBA triangle_color;
	std_msgs::msg::ColorRGBA triangle_color2;
	std_msgs::msg::ColorRGBA triangle_color3;
	marker.header.frame_id = "map";
	marker.header.stamp = this->now();
	marker.ns = "cpp_planner";
	marker.id = 0;
	marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
	marker.action = visualization_msgs::msg::Marker::ADD;
	marker.pose.position.x = 0;
	marker.pose.position.y = 0;
	marker.pose.position.z = 0;
	marker.pose.orientation.x = 0.0;
	marker.pose.orientation.y = 0.0;
	marker.pose.orientation.z = 0.0;
	marker.pose.orientation.w = 1.0;
	marker.scale.x = 1;
	marker.scale.y = 1;
	marker.scale.z = 1;
	triangle_color.a = 1.0;
	triangle_color.r = 0.0;
	triangle_color.g = 1.0;
	triangle_color.b = 0.0;	
	triangle_color2.a = 1.0;
	triangle_color2.r = 0.8;
	triangle_color2.g = 1.0;
	triangle_color2.b = 0.0;	
	triangle_color3.a = 1.0;
	triangle_color3.r = 0.0;
	triangle_color3.g = 0.5;
	triangle_color3.b = 0.5;
	double max_view_color = 1;
	double min_view_color = 9999999;
	if (color_as_redundancy)
	{
		for (size_t j = 0; j < mesh->size(); ++j)
		{
			int vp_count = mesh_to_vp_map[j].size();
			if (vp_count > max_view_color)
			{
				max_view_color = vp_count;
			}
			if (vp_count < min_view_color)
			{
				min_view_color = vp_count;
			}
		}
	}

	geometry_msgs::msg::Point pt;
	for (size_t j = 0; j < mesh->size(); ++j)
	{
		if (color_as_redundancy)
		{
			int vp_count = mesh_to_vp_map[j].size();
			if (vp_count == 0)
            {
                triangle_color.r = 0;
                triangle_color.g = 1;
                triangle_color.b = 0;
            }
            else
            {
                double view_mixer = std::min(vp_count, (int) max_view_color)/max_view_color;
                triangle_color.r = view_mixer;
                triangle_color.g = 0;
                triangle_color.b = 1 - view_mixer;
            }
			triangle_color2 = triangle_color;
			triangle_color3 = triangle_color;
		}
		const mesh_utils::Triangle& triangle = (*mesh)[j];
		pt.x = triangle.vertices[0].x();
		pt.y = triangle.vertices[0].y();
		pt.z = triangle.vertices[0].z();
		marker.points.push_back(pt);
		marker.colors.push_back(triangle_color);

		pt.x = triangle.vertices[1].x();
		pt.y = triangle.vertices[1].y();
		pt.z = triangle.vertices[1].z();
		marker.points.push_back(pt);
		marker.colors.push_back(triangle_color2);

		pt.x = triangle.vertices[2].x();
		pt.y = triangle.vertices[2].y();
		pt.z = triangle.vertices[2].z();
		marker.points.push_back(pt);
		marker.colors.push_back(triangle_color3);
	}
	return marker;
}

nav_msgs::msg::Path InspectionPlanner::create_path_msg()
{
	nav_msgs::msg::Path path;
	path.header.frame_id = "map";
	path.header.stamp = this->now();
	path.poses.reserve(final_path.size());

	for (size_t j = 0; j < final_path.size(); ++j)
	{
		const int idx = final_path[j];
		geometry_msgs::msg::PoseStamped ps;
		ps.header = path.header;
		ps.pose.position.x = vp_positions[idx].x();
		ps.pose.position.y = vp_positions[idx].y();
		ps.pose.position.z = vp_positions[idx].z();

		// 相机轴（指向目标体素）作为位姿的 X 轴，roll 由最小旋转确定
		Eigen::Quaternionf q;
		q.setFromTwoVectors(Eigen::Vector3f::UnitX(), vp_orientation_vec[idx].normalized());
		ps.pose.orientation.x = q.x();
		ps.pose.orientation.y = q.y();
		ps.pose.orientation.z = q.z();
		ps.pose.orientation.w = q.w();
		path.poses.push_back(ps);
	}
	return path;
}

visualization_msgs::msg::MarkerArray InspectionPlanner::create_vps_visualization_msg(bool color_as_redundancy = false)
{
	visualization_msgs::msg::MarkerArray marker_array;
	visualization_msgs::msg::Marker marker;
	marker.header.frame_id = "map";
	marker.header.stamp = this->now();
	marker.ns = "cpp_planner";
	
	marker.type = visualization_msgs::msg::Marker::ARROW;
	marker.action = visualization_msgs::msg::Marker::ADD;
	if (color_as_redundancy)
	{
		marker.scale.x = 1.5 * rviz_scale_;
		marker.scale.y = .3 * rviz_scale_;
		marker.scale.z = .3 * rviz_scale_;
	}
	else
	{
		marker.scale.x = 1 * rviz_scale_;
		marker.scale.y = .1 * rviz_scale_;
		marker.scale.z = .1 * rviz_scale_;
	}
	
	marker.color.a = 1.0;
	marker.color.r = 1.0;
	marker.color.g = 0.0;
	marker.color.b = 0.0;	
	double max_view_color = 1;
	double min_view_color = 9999999;
	if (color_as_redundancy)
	{
		for (auto i = 0u; i < vp_positions.size(); i++)
		{
			if (!vp_keep[i]) 
			{
				continue;
			}
			int vp_count = vp_to_mesh_map[i].size();
			if (vp_count > max_view_color)
			{
				max_view_color = vp_count;
			}
			if (vp_count < min_view_color)
			{
				min_view_color = vp_count;
			}
		}
	}

	Eigen::Quaternionf orientation;
	size_t kept_count = 0;
	for (size_t i = 0; i < vp_keep.size(); ++i)
	{
		if (vp_keep[i]) kept_count++;
	}
	const size_t viz_cap = 8000;
	const size_t viz_stride = (kept_count > viz_cap) ? (kept_count + viz_cap - 1) / viz_cap : 1;
	for (auto i = 0u; i < vp_positions.size(); i++) 
	{
		if (!vp_keep[i])
		{
			continue;
		}
		if ((i % viz_stride) != 0)
		{
			continue;  // 候选视点只抽稀展示，选中的视点全量展示
		}
		marker.id = i;
		marker.pose.position.x = vp_positions[i].x();
		marker.pose.position.y = vp_positions[i].y();
		marker.pose.position.z = vp_positions[i].z();
		orientation = mesh_utils::vector_to_quaternion(vp_orientation_vec[i]);
		marker.pose.orientation.x = orientation.x();
		marker.pose.orientation.y = orientation.y();
		marker.pose.orientation.z = orientation.z();
		marker.pose.orientation.w = orientation.w();
		if (color_as_redundancy)
		{
			int vp_count = vp_to_mesh_map[i].size();
			double view_mixer = std::min(vp_count, (int) max_view_color)/max_view_color;
			marker.color.r = view_mixer;
			marker.color.g = 0.0;
			marker.color.b = 1 - view_mixer;
		}
		marker_array.markers.push_back(marker);
	}
	return marker_array;
}

void InspectionPlanner::determine_visibility(bool save_mesh_to_vp_map = true)
{
    RCLCPP_INFO(this->get_logger(), "Calculating visibility for vps");
    auto start_time = this->now();
    // Resize the vectors before filling for faster execution
    mesh_to_vp_map.resize(mesh->size());
    vp_to_mesh_map.resize(vp_positions.size());

    // Determine visibility
    for (size_t i = 0; i < vp_positions.size(); ++i) // Viewpoints
    {
        const auto& vp_pose = vp_positions[i];
        const auto& vp_orient = vp_orientation_vec[i];
        // bool no_meshes_visible = true;
        // TODO Or already computed below? Just need to evaluate? Just look at all visible meshes and make sure they don't occlude each other?
        // actually still more complex. Need to look at all triangles, not just those passing the test
        // TODO triangles can be viewed even if the ray from vp to mesh passes through other meshes 
        for (size_t j = 0; j < mesh->size(); ++j) // Mesh triangles
        {
            const mesh_utils::Triangle& triangle = (*mesh)[j];
            bool all_corners_visible = true;
            for (size_t k = 0; k < triangle.vertices.size(); ++k) // Check all three corners
            {
                Eigen::Vector3f ray_direction(triangle.vertices[k] - vp_pose);
                ray_direction.normalize();
                if (!mesh_utils::ray_views_point(vp_pose, vp_orient, ray_direction, mesh_surface_normals[j],
                                    triangle.vertices[k], max_incidence_angle_, max_view_distance_,
                                    camera_half_fov_))
                {
                    all_corners_visible = false;
                    break;
                }
            }
            if (all_corners_visible) // Check if the segment from the viewpoint to the vertex intersects any other triangle
            {
                for (size_t k = 0; k < triangle.vertices.size(); ++k) // Check all three corners
                {
                    // ESDF 首命中：不再遍历全部三角面
                    if (is_occluded(vp_pose, triangle.vertices[k], static_cast<int>(j)))
                    {
                        all_corners_visible = false;
                        break;
                    }
                }
            }
            if (all_corners_visible)
            {
                // no_meshes_visible = false;
                if (save_mesh_to_vp_map)
                {
                    mesh_to_vp_map[j].push_back(i);
                }
                vp_to_mesh_map[i].push_back(j);
            }
        } 
    }
    RCLCPP_INFO_STREAM(this->get_logger(), "Time to calc visibility: " << this->now().seconds() - start_time.seconds()); 
}


bool InspectionPlanner::create_vps_for_all_triangles()
{
	RCLCPP_INFO(this->get_logger(), "**Creating all vps**");
	int in_collision_count = 0;
    int inside_mesh_count = 0;
    int occlusions_count = 0;
	for (std::vector<mesh_utils::Triangle>::iterator it = mesh->begin(); it != mesh->end(); it++)
	{
		int polygon_size = it->vertices.size();
		// RCLCPP_INFO_STREAM_ONCE(this->get_logger(), "Size is " << polygon_size);

		// Check that all polygons are triangles
		if (polygon_size != 3)
		{
			RCLCPP_ERROR(this->get_logger(), "Encountered polygon not of size 3");
			return false;
		}
		const Eigen::Vector3f v0(it->vertices[0].x(), it->vertices[0].y(), it->vertices[0].z());
		const Eigen::Vector3f v1(it->vertices[1].x(), it->vertices[1].y(), it->vertices[1].z());
		const Eigen::Vector3f v2(it->vertices[2].x(), it->vertices[2].y(), it->vertices[2].z()); 

		Eigen::Vector3f surface_normal = mesh_utils::calculate_surface_normal(v0, v1, v2);
		mesh_surface_normals.push_back(surface_normal);
		Eigen::Vector3f centroid = mesh_utils::calculate_centroid(v0, v1, v2);
        Eigen::Vector3f new_vp;
        for (int i = 0; i<2; i++)
        {
            surface_normal = (1-2*i)*surface_normal;
            // Find viewpoint out from mesh, set the viewing angle as opposite of the normal.
            new_vp = centroid + surface_normal*distance_from_surface_;

            // Check for collisions
            // TODO adjust vp if in collision. 
            if (is_collision(new_vp))
            {
                in_collision_count++;
                continue;
            }

            ///////////////// check for occlusions
            // TODO adjust vp if occluded
            const int cur_face = static_cast<int>(std::distance(mesh->begin(), it));
            bool all_corners_visible = true;
            for (size_t k = 0; k < it->vertices.size(); ++k) // Check all three corners
            {
                // ESDF 首命中：从视点射向该角点，途中进入实体即判遮挡。
                // 不再遍历全部三角面，因此不存在"共边邻居判成遮挡"的假阳性。
                if (is_occluded(new_vp, it->vertices[k], cur_face))
                {
                    all_corners_visible = false;
                    break;
                }
            }
            if (!all_corners_visible)
            {
                occlusions_count++;
                continue;
            }

            ////////////////////// check for inside mesh
            // ESDF 已在 is_collision() 中统一处理"内部 + 太近"；仅在 ESDF 缺失时保留旧的奇偶兜底
            if (esdf_.empty() && mesh_utils::is_point_inside_mesh(new_vp, surface_normal, *mesh))
            {
                inside_mesh_count++;
                continue;
            }

            vp_positions.push_back(new_vp);
            vp_orientation_vec.push_back(-surface_normal); // pointing to surface normal, so negative
        }

	}
	vp_keep.resize(vp_positions.size(), true);
	if (in_collision_count > 0)
	{
		RCLCPP_WARN_STREAM(this->get_logger(), "Didn't create " 
			<< in_collision_count << " vps because of collisions");
	}
    if (occlusions_count > 0)
	{
		RCLCPP_WARN_STREAM(this->get_logger(), "Didn't create " 
			<< occlusions_count << " vps because of occlusions");
	}
    if (inside_mesh_count > 0)
	{
		RCLCPP_WARN_STREAM(this->get_logger(), "Didn't create " 
			<< inside_mesh_count << " vps because inside mesh");
	}
	return true;
}

bool InspectionPlanner::mesh_to_iterative_vps()
{
	RCLCPP_INFO(this->get_logger(), "Running Iterative VP creation");
	auto start_time = this->now();
	if (!mesh)
	{
		RCLCPP_ERROR(this->get_logger(), "Called VP sampling, but there is no mesh");
		return false;
	}

	// Create viewpoint for all triangles
	if (!create_vps_for_all_triangles())
	{
		return false;
	}
	
	if (this->visualize_mesh_)
	{
		visualization_msgs::msg::MarkerArray marker_array = this->create_vps_visualization_msg();
		// RCLCPP_INFO(this->get_logger(), "Publishing the vps!");
		all_vps_publisher_->publish(marker_array);
	}

	// Calculate visibility and view redundancy for each surface.
	determine_visibility();

    // check how many meshes can't be seen
    int mesh_not_seen_count = 0;
    for (size_t j = 0; j < mesh->size(); ++j)
	{
        int vp_count = mesh_to_vp_map[j].size();
        if (vp_count == 0)
        {
            mesh_not_seen_count++;
        }
    }
    RCLCPP_WARN(this->get_logger(), "%d Meshes not seen by view points before reduction", mesh_not_seen_count);

	// Visualize with redundancy as color. 
	if (this->visualize_mesh_)
	{
		visualization_msgs::msg::Marker marker = this->create_mesh_visualization_msg(true);
		// RCLCPP_INFO(this->get_logger(), "Publishing the mesh visualization with redundancy color!");
		mesh_colored_as_views_->publish(marker);
		visualization_msgs::msg::MarkerArray marker_array = this->create_vps_visualization_msg(true);
		// RCLCPP_INFO(this->get_logger(), "Publishing the vps with color based on number mesh seen!");
		vps_redundancy_publisher_->publish(marker_array);
	}

	// Iterate over list and remove as many as possible
	RCLCPP_INFO(this->get_logger(), "Removing Unnecessary Viewpoints");
	size_t vp_index = 0;
	int count_removed = 0;
	int count_vp_sees_nothing = 0;
	while (vp_index < vp_positions.size())
	{
		// Check if all triangles viewed by vp have above the min_view_redundancy, and can be removed
		bool can_remove = true;
		if (vp_to_mesh_map[vp_index].size() == 0)
		{
			vp_index++;
			count_vp_sees_nothing++;
			continue; // TODO, need better way. Each vp should be able to view its assigned mesh. 
			// Maybe have the vp move back from surface? Incident angle though?
		}
		for (size_t i = 0; i < vp_to_mesh_map[vp_index].size(); i++)
		{
			int mesh_index_i_of_vp = vp_to_mesh_map[vp_index][i];
			if (mesh_to_vp_map[mesh_index_i_of_vp].size() <= min_view_redundancy_)
			{
				vp_index++;
				can_remove = false;
				break;
			}
		}
		// TODO swap to pointers. For now just make a vp_keep vector. Will be faster too. 
		if (can_remove)
		{
			vp_keep[vp_index] = false;
			count_removed++;
			// Update the mesh to viewpoint map to not include this viewpoint
			for (size_t i = 0; i < vp_to_mesh_map[vp_index].size(); i++)
			{
				int mesh_index_i_of_vp = vp_to_mesh_map[vp_index][i];
				std::vector<int>::iterator position = std::find(
					mesh_to_vp_map[mesh_index_i_of_vp].begin(), 
					mesh_to_vp_map[mesh_index_i_of_vp].end(), 
					vp_index); // looks for vp_index 
				if (position != mesh_to_vp_map[mesh_index_i_of_vp].end())
				{
					mesh_to_vp_map[mesh_index_i_of_vp].erase(position);
				}
			}
			vp_index++; // TODO remove later when switch to pointers
		}
	}
	RCLCPP_INFO(this->get_logger(), "Finished Trimming");
	RCLCPP_INFO_STREAM(this->get_logger(), "Number VPs that can't see anything (and kept): " << count_vp_sees_nothing);
	RCLCPP_INFO_STREAM(this->get_logger(), "Number of VPs before and after: " 
		<< vp_positions.size() 
		<< " -> " 
		<< vp_positions.size() - count_removed);

    // check how many meshes can't be seen
    mesh_not_seen_count = 0;
    for (size_t j = 0; j < mesh->size(); ++j)
	{
        int vp_count = mesh_to_vp_map[j].size();
        if (vp_count == 0)
        {
            mesh_not_seen_count++;
        }
    }
    RCLCPP_WARN(this->get_logger(), "%d Meshes not seen by view points after reduction", mesh_not_seen_count);

	// Visualize the updates after trimming
	if (this->visualize_mesh_)
	{
		visualization_msgs::msg::Marker marker = this->create_mesh_visualization_msg(true);
		// RCLCPP_INFO(this->get_logger(), "Publishing the mesh visualization with removed vps!");
		mesh_colored_as_views_after_trim_->publish(marker);
		visualization_msgs::msg::MarkerArray marker_array = this->create_vps_visualization_msg(true);
		// RCLCPP_INFO(this->get_logger(), "Publishing the reduced number of vps!");
		vps_after_trim_->publish(marker_array);	
	}
	RCLCPP_INFO_STREAM(this->get_logger(), "Total time to solve: " << this->now().seconds() - start_time.seconds()); 

	return true;
}

bool InspectionPlanner::mesh_to_greedy_vps()
{
	RCLCPP_INFO(this->get_logger(), "Running Greedy VP Creation");
	auto start_time = this->now();

	// ===== 体素口径：覆盖面 = ESDF 的外表面体素 =====
	if (voxel_mode_)
	{
		if (candidate_mode_ == "sv_gapfill")
		{
			const auto t_sv0 = this->now();
			int n_sv = 0, n_raw_sv_vps = 0;
			if (!create_vps_sv_pool(n_sv, n_raw_sv_vps))
			{
				return false;
			}
			const double t_sv_s = this->now().seconds() - t_sv0.seconds();
			const size_t n_sv_vps = vp_positions.size();

			// Pass 1: 计算 SV 主池在全量 0.1m 表面体素上的可见性
			mesh_to_vp_map.assign(target_count_, {});
			vp_to_mesh_map.assign(n_sv_vps, {});
			long long tested_main = 0, gated_main = 0, edges_main = 0;
			const auto t_vm0 = this->now();
			compute_visibility_range(0, n_sv_vps, true, tested_main, gated_main, edges_main);
			const double t_vis_main_s = this->now().seconds() - t_vm0.seconds();

			int uncov_before = 0;
			for (int t = 0; t < target_count_; ++t)
			{
				if (mesh_to_vp_map[t].empty())
				{
					uncov_before++;
				}
			}

			// Pass 2 (可选): 缺口补采——仅对 SV 主池未覆盖的残余体素调用三级 make_viewpoint_pose
			long long tested_gap = 0, gated_gap = 0, edges_gap = 0;
			int n_gap_added = 0, n_gap_dedup = 0, n_gap_unreach = 0;
			double t_gap_gen_s = 0.0, t_vis_gap_s = 0.0;
			if (sv_gap_fill_ && uncov_before > 0)
			{
				const auto t_gg0 = this->now();
				const float cell_sz = 0.10f;
				const float dedup_pos2 = 0.05f * 0.05f;
				const float dedup_cos = static_cast<float>(std::cos(3.0 * M_PI / 180.0));
				auto cellKey = [&](const Eigen::Vector3f &p) -> int64_t {
					int64_t ix = static_cast<int64_t>(std::floor(p.x() / cell_sz));
					int64_t iy = static_cast<int64_t>(std::floor(p.y() / cell_sz));
					int64_t iz = static_cast<int64_t>(std::floor(p.z() / cell_sz));
					return ((ix & 0x1FFFFFLL) << 42) | ((iy & 0x1FFFFFLL) << 21) | (iz & 0x1FFFFFLL);
				};
				std::unordered_map<int64_t, std::vector<int>> grid;
				grid.reserve(n_sv_vps * 2 + 1024);
				for (size_t i = 0; i < n_sv_vps; ++i)
				{
					grid[cellKey(vp_positions[i])].push_back(static_cast<int>(i));
				}
				auto isDup = [&](const Eigen::Vector3f &c, const Eigen::Vector3f &a) -> bool {
					const int64_t cx = static_cast<int64_t>(std::floor(c.x() / cell_sz));
					const int64_t cy = static_cast<int64_t>(std::floor(c.y() / cell_sz));
					const int64_t cz = static_cast<int64_t>(std::floor(c.z() / cell_sz));
					for (int dz = -1; dz <= 1; ++dz)
					for (int dy = -1; dy <= 1; ++dy)
					for (int dx = -1; dx <= 1; ++dx)
					{
						int64_t k = (((cx + dx) & 0x1FFFFFLL) << 42) | (((cy + dy) & 0x1FFFFFLL) << 21) | ((cz + dz) & 0x1FFFFFLL);
						auto it = grid.find(k);
						if (it == grid.end()) continue;
						for (int idx : it->second)
						{
							if ((vp_positions[idx] - c).squaredNorm() < dedup_pos2 && vp_orientation_vec[idx].dot(a) > dedup_cos)
							{
								return true;
							}
						}
					}
					return false;
				};

				int n_gap_oblique_added = 0;
				for (int t = 0; t < target_count_; ++t)
				{
					if (!mesh_to_vp_map[t].empty()) continue;
					Eigen::Vector3f c, axis;
					int kind = -1;
					bool ok = make_viewpoint_pose(voxel_surface_.position(t), voxel_surface_.normal(t), c, axis, kind);
					bool used_obl = false;
					if (!ok && sv_gap_oblique_)
					{
						ok = make_oblique_viewpoint_pose(voxel_surface_.position(t), voxel_surface_.normal(t), c, axis);
						used_obl = ok;
					}
					if (!ok)
					{
						n_gap_unreach++;
						continue;
					}
					if (isDup(c, axis))
					{
						n_gap_dedup++;
						continue;
					}
					const int new_idx = static_cast<int>(vp_positions.size());
					vp_positions.push_back(c);
					vp_orientation_vec.push_back(axis);
					vp_to_mesh_map.emplace_back();
					grid[cellKey(c)].push_back(new_idx);
					n_gap_added++;
					if (used_obl) n_gap_oblique_added++;
				}
				t_gap_gen_s = this->now().seconds() - t_gg0.seconds();

				if (n_gap_added > 0)
				{
					const auto t_vg0 = this->now();
					compute_visibility_range(n_sv_vps, vp_positions.size(), true, tested_gap, gated_gap, edges_gap);
					t_vis_gap_s = this->now().seconds() - t_vg0.seconds();
				}
				RCLCPP_INFO_STREAM(this->get_logger(),
					"[sv_gapfill] oblique=" << (sv_gap_oblique_ ? "on" : "off")
					<< " oblique_added=" << n_gap_oblique_added);
			}

			vp_keep.assign(vp_positions.size(), true);
			RCLCPP_INFO_STREAM(this->get_logger(),
				"[sv_gapfill] SV=" << n_sv << " raw_sv_vps=" << n_raw_sv_vps
				<< " sv_vps=" << n_sv_vps
				<< " | uncov_before_gap=" << uncov_before
				<< " (" << (100.0 * uncov_before / std::max(1, target_count_)) << "%)"
				<< " | gap_fill=" << (sv_gap_fill_ ? "on" : "off")
				<< " added=" << n_gap_added << " dedup=" << n_gap_dedup << " unreach=" << n_gap_unreach
				<< " | total_vps=" << vp_positions.size());
			RCLCPP_INFO_STREAM(this->get_logger(),
				"[sv_gapfill] t_sv=" << t_sv_s << "s t_vis_main=" << t_vis_main_s
				<< "s t_gap_gen=" << t_gap_gen_s << "s t_vis_gap=" << t_vis_gap_s
				<< "s | edges_main=" << edges_main << " edges_gap=" << edges_gap
				<< " total_edges=" << (edges_main + edges_gap)
				<< " candidates=" << (tested_main + tested_gap)
				<< " passed_geom=" << (gated_main + gated_gap));
			RCLCPP_INFO_STREAM(this->get_logger(), "Time to calc visibility: " << (t_vis_main_s + t_vis_gap_s));
			RCLCPP_INFO_STREAM(this->get_logger(), "candidates " << (tested_main + tested_gap)
				<< " | passed geometry " << (gated_main + gated_gap)
				<< " | occluded " << ((gated_main + gated_gap) - (edges_main + edges_gap))
				<< " | visibility edges " << (edges_main + edges_gap));
		}
		else
		{
			if (!create_vps_for_all_voxels())
			{
				return false;
			}
			if (this->visualize_mesh_)
			{
				all_vps_publisher_->publish(this->create_vps_visualization_msg());
			}
			determine_visibility_voxels(true);
		}

		if (this->visualize_mesh_ && candidate_mode_ == "sv_gapfill")
		{
			all_vps_publisher_->publish(this->create_vps_visualization_msg());
		}

		int not_seen = 0;
		for (int t = 0; t < target_count_; ++t)
		{
			if (mesh_to_vp_map[t].empty())
			{
				not_seen++;
			}
		}
		RCLCPP_WARN_STREAM(this->get_logger(), not_seen << " / " << target_count_
			<< " surface voxels unseen by ANY viewpoint before selection ("
			<< (100.0 * not_seen / std::max(1, target_count_)) << "%)");

		if (this->visualize_mesh_)
		{
			mesh_colored_as_views_->publish(this->create_mesh_visualization_msg(true));
			vps_redundancy_publisher_->publish(this->create_vps_visualization_msg(true));
		}

		double coverage = 0.0;
		if (!greedy_select_voxels(coverage))
		{
			return false;
		}
		if (this->visualize_mesh_)
		{
			mesh_colored_as_views_after_trim_->publish(this->create_mesh_visualization_msg(true));
			vps_after_trim_->publish(this->create_vps_visualization_msg(true));
		}
		RCLCPP_INFO_STREAM(this->get_logger(), "Total time to find vps: "
			<< this->now().seconds() - start_time.seconds());
		return true;
	}

	if (!mesh)
	{
		RCLCPP_ERROR(this->get_logger(), "Called VP sampling, but there is no mesh! Exiting");
		return false;
	}

	// Create viewpoint for all triangles
	if (!create_vps_for_all_triangles())
	{
		return false;
	}
	
	if (this->visualize_mesh_)
	{
		visualization_msgs::msg::MarkerArray marker_array = this->create_vps_visualization_msg();
		RCLCPP_INFO(this->get_logger(), "Publishing the vps!");
		all_vps_publisher_->publish(marker_array);
	}

	// Calculate visibility and view redundancy for each surface.
	determine_visibility(true);
        
    // check how many meshes can't be seen
    int mesh_not_seen_count = 0;
    for (size_t j = 0; j < mesh->size(); ++j)
	{
        int vp_count = mesh_to_vp_map[j].size();
        if (vp_count == 0)
        {
            mesh_not_seen_count++;
        }
	}
    mesh_to_vp_map.clear();
    mesh_to_vp_map.resize(mesh->size());
    RCLCPP_WARN(this->get_logger(), "%d Meshes not seen by view points before reduction", mesh_not_seen_count);

	// Visualize with redundancy as color. 
	if (this->visualize_mesh_)
	{
		visualization_msgs::msg::Marker marker = this->create_mesh_visualization_msg(true);
		RCLCPP_DEBUG(this->get_logger(), "Publishing the mesh visualization with redundancy color!");
		mesh_colored_as_views_->publish(marker);
		visualization_msgs::msg::MarkerArray marker_array = this->create_vps_visualization_msg(true);
		RCLCPP_DEBUG(this->get_logger(), "Publishing the vps with color based on number mesh seen!");
		vps_redundancy_publisher_->publish(marker_array);
	}

	// Greedily keep nodes
	RCLCPP_INFO(this->get_logger(), "**Greedily selecting nodes**");
	vp_keep.resize(vp_positions.size(), false);
	std::fill(vp_keep.begin(), vp_keep.end(), false);
	int count_added = 0;
	int count_vp_sees_nothing = 0;

	std::vector<std::pair<int, int>> vp_to_value_pair;
	for (size_t i = 0; i < vp_to_mesh_map.size(); i++)
	{
		// If vp has a score of 0, add right away and don't add to sort pair list
		if (vp_to_mesh_map[i].size() == 0)
		{
			count_vp_sees_nothing++;
			count_added++;
			vp_keep[i] = true;
			continue; // TODO, need better way. Each vp should be able to view its assigned mesh. 
			// Maybe have the vp move back from surface? Incident angle though?
			// This shouldn't happen in the future. Means there isn't full coverage. But best to its
			// abilities. 
		}
		
		// Create new entry
		vp_to_value_pair.push_back(std::make_pair(i, vp_to_mesh_map[i].size()));
	}
	// Sort the vector of pairs based on value
	sort(vp_to_value_pair.begin(), vp_to_value_pair.end(), [=](std::pair<int, int>& a, std::pair<int, int>& b)
	{
		return a.second > b.second;
	}
	);

	RCLCPP_INFO_STREAM(this->get_logger(), "High vp index and value: " << vp_to_value_pair.front().first << ", " << vp_to_value_pair.front().second);
	RCLCPP_INFO_STREAM(this->get_logger(), "Low vp index and value: " << vp_to_value_pair.back().first << ", " << vp_to_value_pair.back().second);
    
    // Make copies of the maps
    auto vp_to_mesh_map_copy = vp_to_mesh_map;
    auto mesh_to_vp_map_copy = mesh_to_vp_map;
        
    // Initialize true maps to keep track of selected viewpoints and meshes
    std::vector<std::vector<int>> true_vp_to_mesh_map(vp_to_mesh_map.size());
    std::vector<std::vector<int>> true_mesh_to_vp_map(mesh_to_vp_map.size());

    // Main loop to greedily select viewpoints
    while (!vp_to_value_pair.empty()) {
        // Find the largest vp_to_value_pair
        auto max_it = std::max_element(vp_to_value_pair.begin(), vp_to_value_pair.end(),
                                    [](const std::pair<int, int>& a, const std::pair<int, int>& b) {
                                        return a.second < b.second;
                                    });

        // Check if the maximum element's second value is zero
        if (max_it->second == 0) {
            break;
        }

        // Commit it to vp_keep
        int top_vp_index = max_it->first;
        vp_keep[top_vp_index] = true;

        // Add the selected viewpoint and its meshes to the true maps
        true_vp_to_mesh_map[top_vp_index] = vp_to_mesh_map[top_vp_index];
        for (const auto& mesh : vp_to_mesh_map[top_vp_index]) {
            true_mesh_to_vp_map[mesh].push_back(top_vp_index);
        }

        // Remove it from vp_to_value_pair
        vp_to_value_pair.erase(max_it);


        // Update vp_to_mesh_map_copy and remove meshes seen by that vp if they meet min_view_redundancy_
        std::vector<int> meshes_to_remove = vp_to_mesh_map_copy[top_vp_index];
        for (int mesh : meshes_to_remove) {
            if (true_mesh_to_vp_map[mesh].size() >= min_view_redundancy_) {
                for (auto& vp_meshes : vp_to_mesh_map_copy) {
                    vp_meshes.erase(std::remove(vp_meshes.begin(), vp_meshes.end(), mesh), vp_meshes.end());
                }
            }
        }

        // Reset vp_to_value_pair
        vp_to_value_pair.clear();
        for (size_t i = 0; i < vp_to_mesh_map_copy.size(); i++) {
            if (!vp_keep[i]) {
                vp_to_value_pair.push_back(std::make_pair(i, vp_to_mesh_map_copy[i].size()));
            }
        }

        count_added++;
    }

    // Replace the original maps with the true maps
    vp_to_mesh_map = std::move(true_vp_to_mesh_map);
    mesh_to_vp_map = std::move(true_mesh_to_vp_map);

	RCLCPP_INFO(this->get_logger(), "Finished vp selection");
	RCLCPP_INFO_STREAM(this->get_logger(), "Number VPs that can't see anything (and kept): " << count_vp_sees_nothing);
	RCLCPP_INFO_STREAM(this->get_logger(), "Number of VPs before and after: " 
		<< vp_positions.size() 
		<< " -> " 
		<< count_added);

	// Visualize the updates after trimming
	if (this->visualize_mesh_)
	{
		visualization_msgs::msg::Marker marker = this->create_mesh_visualization_msg(true);
		RCLCPP_DEBUG(this->get_logger(), "Publishing the mesh visualization with removed vps!");
		mesh_colored_as_views_after_trim_->publish(marker);
		visualization_msgs::msg::MarkerArray marker_array = this->create_vps_visualization_msg(true);
		RCLCPP_DEBUG(this->get_logger(), "Publishing the reduced number of vps!");
		vps_after_trim_->publish(marker_array);	
	}
	RCLCPP_INFO_STREAM(this->get_logger(), "Total time to find vps: " << this->now().seconds() - start_time.seconds()); 
    
    // check how many meshes can't be seen
    mesh_not_seen_count = 0;
    for (size_t j = 0; j < mesh->size(); ++j)
	{
        int vp_count = mesh_to_vp_map[j].size();
        if (vp_count == 0)
        {
            mesh_not_seen_count++;
        }
	}
    RCLCPP_WARN(this->get_logger(), "%d Meshes not seen by view points after reduction", mesh_not_seen_count);

	return true;
}

// ===================== 体素口径实现 =====================

bool InspectionPlanner::make_viewpoint_pose(const Eigen::Vector3f &p, const Eigen::Vector3f &n,
                                            Eigen::Vector3f &c_out, Eigen::Vector3f &axis_out, int &kind) const
{
	const float margin = static_cast<float>(min_distance_);
	const float dmax = static_cast<float>(distance_from_surface_);
	const float cos_inc = static_cast<float>(std::cos(max_incidence_angle_ * M_PI / 180.0));
	const float tan_inc = static_cast<float>(std::tan(max_incidence_angle_ * M_PI / 180.0)) * 0.95f;

	auto inBand = [&](const Eigen::Vector3f &c) {
		return c.z() >= min_height_ && c.z() <= max_height_;
	};
	// 位姿合法性：入射角（相对该体素法线）+ 视线不被挡
	auto accept = [&](const Eigen::Vector3f &c) -> bool {
		const Eigen::Vector3f d = p - c;
		const float len = d.norm();
		if (len < 1e-4f)
		{
			return false;
		}
		const Eigen::Vector3f u = d / len;
		if (-n.dot(u) < cos_inc)
		{
			return false;
		}
		if (is_occluded(c, p))
		{
			return false;
		}
		c_out = c;
		axis_out = u;  // 相机轴指向目标体素
		return true;
	};

	// 0) 基准：沿法线取最大工作距离
	{
		const Eigen::Vector3f c = p + n * dmax;
		if (inBand(c) && esdf_.signedDistance(c) >= margin && accept(c))
		{
			kind = 0;
			return true;
		}
	}

	// 1) 径向修复：缩短工作距离。主要是机腹——c.z 随 d 减小而抬高，回到高度带内
	for (float f : {0.80f, 0.66f, 0.53f})
	{
		const Eigen::Vector3f c = p + n * (dmax * f);
		if (inBand(c) && esdf_.signedDistance(c) >= margin && accept(c))
		{
			kind = 1;
			return true;
		}
	}

	// 2) 横向修复：沿 ∇sdf 往空旷处挪。主要是凹角——侧向净空不足，仅改距离无效
	for (float f : {1.0f, 0.66f})
	{
		Eigen::Vector3f c = p + n * (dmax * f);
		for (int it = 0; it < 6; ++it)
		{
			if (inBand(c) && esdf_.signedDistance(c) >= margin && accept(c))
			{
				kind = 2;
				return true;
			}
			const float s = esdf_.signedDistance(c);
			const Eigen::Vector3f g = esdf_.gradient(c);
			c += g * std::min(std::max(margin - s, 0.08f), 0.30f);

			const Eigen::Vector3f t = c - p;
			const float dn = t.dot(n);
			const Eigen::Vector3f lat = t - n * dn;
			// 侧向位移必须留在入射角锥内，否则这个视点拍的就不是这个面了
			if (dn < 0.3f || lat.norm() > dn * tan_inc)
			{
				break;
			}
		}
	}
	return false;
}

bool InspectionPlanner::make_oblique_viewpoint_pose(const Eigen::Vector3f &p, const Eigen::Vector3f &n,
                                                    Eigen::Vector3f &c_out, Eigen::Vector3f &axis_out) const
{
	const float margin = static_cast<float>(min_distance_);
	const float dnom = static_cast<float>(distance_from_surface_);
	const float dmax = static_cast<float>(max_view_distance_);
	const double deg2rad = M_PI / 180.0;
	const float cos_inc = static_cast<float>(std::cos(max_incidence_angle_ * deg2rad));

	Eigen::Vector3f ref = (std::abs(n.z()) < 0.9f) ? Eigen::Vector3f(0.f, 0.f, 1.f) : Eigen::Vector3f(1.f, 0.f, 0.f);
	Eigen::Vector3f t1 = n.cross(ref);
	if (t1.norm() < 1e-6f) return false;
	t1.normalize();
	Eigen::Vector3f t2 = n.cross(t1).normalized();

	// 尝试在入射角锥内斜视救回（优先较小的偏角与标称距离，兼顾机腹向上抬高）
	const double tilt1 = std::min(max_incidence_angle_ * 0.55, 35.0);
	const double tilt2 = std::min(max_incidence_angle_ * 0.88, 70.0);
	for (double tilt_deg : {tilt1, tilt2})
	{
		if (tilt_deg < 5.0 || tilt_deg >= max_incidence_angle_) continue;
		const float ct = static_cast<float>(std::cos(tilt_deg * deg2rad));
		const float st = static_cast<float>(std::sin(tilt_deg * deg2rad));
		for (float f : {1.0f, 0.72f, 0.50f})
		{
			const float dist = dnom * f;
			if (dist > dmax || dist < margin) continue;
			for (int k = 0; k < 8; ++k)
			{
				const float phi = static_cast<float>(k * (2.0 * M_PI / 8.0));
				const Eigen::Vector3f dir = (n * ct + (t1 * std::cos(phi) + t2 * std::sin(phi)) * st).normalized();
				const Eigen::Vector3f c = p + dir * dist;
				if (c.z() < min_height_ || c.z() > max_height_) continue;
				if (esdf_.signedDistance(c) < margin) continue;
				const Eigen::Vector3f u = (p - c).normalized();
				if (-n.dot(u) < cos_inc) continue;
				if (is_occluded(c, p)) continue;
				c_out = c;
				axis_out = u;
				return true;
			}
		}
	}
	return false;
}

bool InspectionPlanner::create_vps_for_all_voxels()
{
	RCLCPP_INFO(this->get_logger(), "**Creating all vps (voxel-based)**");
	vp_positions.clear();
	vp_orientation_vec.clear();
	mesh_surface_normals.clear();

	const int S = voxel_surface_.size();
	mesh_surface_normals.reserve(S);
	for (int s = 0; s < S; ++s)
	{
		mesh_surface_normals.push_back(voxel_surface_.normal(s));
	}

	vp_positions.reserve(S);
	vp_orientation_vec.reserve(S);
	int kind_cnt[3] = {0, 0, 0};
	int fail_height = 0, fail_collision = 0, fail_other = 0;
	double sum_standoff = 0.0;
	int short_standoff = 0;

	for (int s = 0; s < S; ++s)
	{
		const Eigen::Vector3f p = voxel_surface_.position(s);
		const Eigen::Vector3f n = voxel_surface_.normal(s);

		Eigen::Vector3f c, axis;
		int kind = -1;
		if (!make_viewpoint_pose(p, n, c, axis, kind))
		{
			// 记录"基准位姿"为何失败，用于区分机腹与凹角
			const Eigen::Vector3f c0 = p + n * static_cast<float>(distance_from_surface_);
			if (c0.z() < min_height_ || c0.z() > max_height_)
			{
				fail_height++;
			}
			else if (esdf_.signedDistance(c0) < static_cast<float>(min_distance_))
			{
				fail_collision++;
			}
			else
			{
				fail_other++;
			}
			continue;
		}
		kind_cnt[kind]++;
		const double d = (c - p).norm();
		sum_standoff += d;
		if (d < 0.95 * distance_from_surface_)
		{
			short_standoff++;
		}
		vp_positions.push_back(c);
		vp_orientation_vec.push_back(axis);
	}

	vp_keep.assign(vp_positions.size(), true);  // 供可视化；greedy 阶段会重置为 false
	RCLCPP_INFO_STREAM(this->get_logger(), "VPs from " << S << " surface voxels -> " << vp_positions.size()
		<< " | base " << kind_cnt[0]
		<< " + radial " << kind_cnt[1]
		<< " + lateral " << kind_cnt[2]
		<< " | unreachable: height " << fail_height
		<< ", collision " << fail_collision
		<< ", other " << fail_other);
	RCLCPP_INFO_STREAM(this->get_logger(), "mean standoff " << (vp_positions.empty() ? 0.0 : sum_standoff / vp_positions.size())
		<< " m | shortened (<95% of nominal) " << short_standoff);
	return true;
}

bool InspectionPlanner::create_vps_sv_pool(int &n_sv_out, int &n_raw_vps_out)
{
	RCLCPP_INFO(this->get_logger(), "**Creating adaptive SV candidate pool (sv_gapfill)**");
	vp_positions.clear();
	vp_orientation_vec.clear();
	mesh_surface_normals.clear();

	const int S = voxel_surface_.size();
	mesh_surface_normals.reserve(S);
	if (S == 0)
	{
		n_sv_out = 0;
		n_raw_vps_out = 0;
		return true;
	}

	const double deg2rad = M_PI / 180.0;
	const double footprint_w = 2.0 * distance_from_surface_ * std::tan(camera_half_fov_ * deg2rad);
	const double r_sv = (sv_radius_m_ > 0.0)
		? sv_radius_m_
		: std::clamp(sv_radius_scale_ * footprint_w, 0.30, 2.00);
	const double max_ang = (sv_max_angle_deg_ > 0.0)
		? sv_max_angle_deg_
		: std::clamp(std::min(max_incidence_angle_, 45.0), 20.0, 45.0);
	const float cos_max = static_cast<float>(std::cos(max_ang * deg2rad));
	const double r_max_sq = (r_sv * 1.75) * (r_sv * 1.75);
	const double inv_r2 = 1.0 / std::max(r_sv * r_sv, 1e-12);

	Eigen::Vector3f pmin = voxel_surface_.position(0);
	std::vector<Eigen::Vector3f> pos(S), nrm(S);
	for (int s = 0; s < S; ++s)
	{
		pos[s] = voxel_surface_.position(s);
		nrm[s] = voxel_surface_.normal(s);
		mesh_surface_normals.push_back(nrm[s]);
		pmin = pmin.cwiseMin(pos[s]);
	}

	// 1) 构建 26-邻域体素邻接图（利用 ESDF 网格整数索引哈希）
	const float pitch = esdf_.pitch();
	const Eigen::Vector3f orig = esdf_.origin();
	auto voxKey = [](int64_t ix, int64_t iy, int64_t iz) -> int64_t {
		return ((ix & 0x1FFFFFLL) << 42) | ((iy & 0x1FFFFFLL) << 21) | (iz & 0x1FFFFFLL);
	};
	std::vector<int64_t> ix(S), iy(S), iz(S);
	std::unordered_map<int64_t, int> key_to_id;
	key_to_id.reserve(S * 2);
	for (int s = 0; s < S; ++s)
	{
		ix[s] = static_cast<int64_t>(std::llround((pos[s].x() - orig.x()) / pitch));
		iy[s] = static_cast<int64_t>(std::llround((pos[s].y() - orig.y()) / pitch));
		iz[s] = static_cast<int64_t>(std::llround((pos[s].z() - orig.z()) / pitch));
		key_to_id[voxKey(ix[s], iy[s], iz[s])] = s;
	}
	std::vector<std::vector<int>> adj(S);
	for (int s = 0; s < S; ++s)
	{
		for (int dz = -1; dz <= 1; ++dz)
		for (int dy = -1; dy <= 1; ++dy)
		for (int dx = -1; dx <= 1; ++dx)
		{
			if (dx == 0 && dy == 0 && dz == 0) continue;
			auto it = key_to_id.find(voxKey(ix[s] + dx, iy[s] + dy, iz[s] + dz));
			if (it != key_to_id.end())
			{
				adj[s].push_back(it->second);
			}
		}
	}

	// 2) 规则种子格选种（按有符号法向分桶，防止薄翼上下表面共享种子）
	std::unordered_map<int64_t, std::vector<int>> cells;
	cells.reserve(S / 8 + 64);
	for (int s = 0; s < S; ++s)
	{
		int64_t cx = static_cast<int64_t>(std::floor((pos[s].x() - pmin.x()) / r_sv));
		int64_t cy = static_cast<int64_t>(std::floor((pos[s].y() - pmin.y()) / r_sv));
		int64_t cz = static_cast<int64_t>(std::floor((pos[s].z() - pmin.z()) / r_sv));
		cells[voxKey(cx, cy, cz)].push_back(s);
	}
	std::vector<int> seeds;
	for (const auto &kv : cells)
	{
		const auto &members = kv.second;
		std::vector<uint8_t> used(members.size(), 0);
		while (true)
		{
			Eigen::Vector3f c_sum = Eigen::Vector3f::Zero();
			int rem_cnt = 0;
			for (size_t k = 0; k < members.size(); ++k)
			{
				if (!used[k])
				{
					c_sum += pos[members[k]];
					rem_cnt++;
				}
			}
			if (rem_cnt == 0) break;
			const Eigen::Vector3f c = c_sum / static_cast<float>(rem_cnt);
			int best_s = -1;
			float best_d2 = std::numeric_limits<float>::infinity();
			for (size_t k = 0; k < members.size(); ++k)
			{
				if (used[k]) continue;
				const float d2 = (pos[members[k]] - c).squaredNorm();
				if (d2 < best_d2)
				{
					best_d2 = d2;
					best_s = members[k];
				}
			}
			seeds.push_back(best_s);
			const Eigen::Vector3f sn = nrm[best_s];
			for (size_t k = 0; k < members.size(); ++k)
			{
				if (!used[k] && nrm[members[k]].dot(sn) >= cos_max)
				{
					used[k] = 1;
				}
			}
		}
	}

	// 3) VCCS 多源同时区域生长（有符号法向距离 1 - n·n_s）
	std::vector<int> labels(S, -1);
	std::vector<double> best_dist(S, std::numeric_limits<double>::infinity());
	using PQItem = std::pair<double, std::pair<int, int>>; // (dist, (label, vox))
	std::priority_queue<PQItem, std::vector<PQItem>, std::greater<PQItem>> pq;
	for (int lbl = 0; lbl < static_cast<int>(seeds.size()); ++lbl)
	{
		const int s = seeds[lbl];
		labels[s] = lbl;
		best_dist[s] = 0.0;
		pq.push({0.0, {lbl, s}});
	}
	while (!pq.empty())
	{
		const auto top = pq.top();
		pq.pop();
		const double d_cur = top.first;
		const int lbl = top.second.first;
		const int u = top.second.second;
		if (d_cur > best_dist[u] + 1e-12 || labels[u] != lbl) continue;
		const Eigen::Vector3f sp = pos[seeds[lbl]];
		const Eigen::Vector3f sn = nrm[seeds[lbl]];
		for (int v : adj[u])
		{
			const double sp_d2 = (pos[v] - sp).squaredNorm();
			if (sp_d2 > r_max_sq) continue;
			const float dot = nrm[v].dot(sn);
			if (dot < cos_max) continue;
			const double d_val = std::sqrt(sv_alpha_ * sp_d2 * inv_r2 + sv_gamma_ * std::max(0.0, 1.0 - static_cast<double>(dot)));
			if (d_val < best_dist[v])
			{
				best_dist[v] = d_val;
				labels[v] = lbl;
				pq.push({d_val, {lbl, v}});
			}
		}
	}

	int n_lbl = static_cast<int>(seeds.size());
	for (int s = 0; s < S; ++s)
	{
		if (labels[s] >= 0) continue;
		int best_l = -1;
		float best_dot = 0.2f;
		for (int v : adj[s])
		{
			const int lv = labels[v];
			if (lv >= 0 && lv < static_cast<int>(seeds.size()))
			{
				const float dot = nrm[s].dot(nrm[seeds[lv]]);
				if (dot > best_dot)
				{
					best_dot = dot;
					best_l = lv;
				}
			}
		}
		labels[s] = (best_l >= 0) ? best_l : n_lbl++;
	}

	// 4) 对每个 SV 取离质心最近的表面 medoid 体素 + 均值法向，复用三级 make_viewpoint_pose
	std::vector<std::vector<int>> members(n_lbl);
	for (int s = 0; s < S; ++s)
	{
		members[labels[s]].push_back(s);
	}

	int n_sv = 0, n_raw = 0, n_unreach = 0;
	int kind_cnt[3] = {0, 0, 0};
	const float dedup_cell = static_cast<float>(std::max(0.10, sv_dedup_pos_m_));
	const float dedup_pos2 = static_cast<float>(sv_dedup_pos_m_ * sv_dedup_pos_m_);
	const float dedup_cos = static_cast<float>(std::cos(sv_dedup_ang_deg_ * deg2rad));
	auto dKey = [&](const Eigen::Vector3f &p) -> int64_t {
		return voxKey(
			static_cast<int64_t>(std::floor(p.x() / dedup_cell)),
			static_cast<int64_t>(std::floor(p.y() / dedup_cell)),
			static_cast<int64_t>(std::floor(p.z() / dedup_cell)));
	};
	std::unordered_map<int64_t, std::vector<int>> vp_grid;
	vp_grid.reserve(n_lbl * 2 + 64);

	for (const auto &mem : members)
	{
		if (mem.empty()) continue;
		n_sv++;
		Eigen::Vector3f c_sum = Eigen::Vector3f::Zero();
		Eigen::Vector3f n_sum = Eigen::Vector3f::Zero();
		for (int s : mem)
		{
			c_sum += pos[s];
			n_sum += nrm[s];
		}
		const Eigen::Vector3f c_mean = c_sum / static_cast<float>(mem.size());
		Eigen::Vector3f n_mean = n_sum.norm() > 1e-6f ? n_sum.normalized() : nrm[mem[0]];
		int medoid = mem[0];
		float best_d2 = std::numeric_limits<float>::infinity();
		for (int s : mem)
		{
			const float d2 = (pos[s] - c_mean).squaredNorm();
			if (d2 < best_d2)
			{
				best_d2 = d2;
				medoid = s;
			}
		}

		Eigen::Vector3f c_vp, axis;
		int kind = -1;
		if (!make_viewpoint_pose(pos[medoid], n_mean, c_vp, axis, kind))
		{
			n_unreach++;
			continue;
		}
		n_raw++;
		const int64_t cx = static_cast<int64_t>(std::floor(c_vp.x() / dedup_cell));
		const int64_t cy = static_cast<int64_t>(std::floor(c_vp.y() / dedup_cell));
		const int64_t cz = static_cast<int64_t>(std::floor(c_vp.z() / dedup_cell));
		bool dup = false;
		for (int dz = -1; dz <= 1 && !dup; ++dz)
		for (int dy = -1; dy <= 1 && !dup; ++dy)
		for (int dx = -1; dx <= 1 && !dup; ++dx)
		{
			auto it = vp_grid.find(voxKey(cx + dx, cy + dy, cz + dz));
			if (it == vp_grid.end()) continue;
			for (int idx : it->second)
			{
				if ((vp_positions[idx] - c_vp).squaredNorm() < dedup_pos2 && vp_orientation_vec[idx].dot(axis) > dedup_cos)
				{
					dup = true;
					break;
				}
			}
		}
		if (dup) continue;
		const int vid = static_cast<int>(vp_positions.size());
		vp_positions.push_back(c_vp);
		vp_orientation_vec.push_back(axis);
		vp_grid[dKey(c_vp)].push_back(vid);
		kind_cnt[kind]++;
	}

	n_sv_out = n_sv;
	n_raw_vps_out = n_raw;
	RCLCPP_INFO_STREAM(this->get_logger(),
		"[sv_pool] footprint_w=" << footprint_w << "m r_sv=" << r_sv << "m max_ang=" << max_ang
		<< "deg | " << S << " vox -> " << n_sv << " SV -> raw " << n_raw
		<< " -> dedup " << vp_positions.size()
		<< " (base " << kind_cnt[0] << " + radial " << kind_cnt[1] << " + lateral " << kind_cnt[2]
		<< ", unreach " << n_unreach << ")");
	return true;
}

void InspectionPlanner::compute_visibility_range(size_t vp_start, size_t vp_end, bool save_voxel_to_vp_map,
                                                 long long &tested_out, long long &gated_out, long long &edges_out)
{
	const double deg2rad = M_PI / 180.0;
	const float cos_fov = static_cast<float>(std::cos(camera_half_fov_ * deg2rad));
	const float cos_inc = static_cast<float>(std::cos(max_incidence_angle_ * deg2rad));
	const float dmax = static_cast<float>(max_view_distance_);
	const float dmax2 = dmax * dmax;
	const float rad = static_cast<float>(max_view_distance_ * std::tan(camera_half_fov_ * deg2rad));

	std::vector<int> cand;
	cand.reserve(8192);
	long long tested = 0, gated = 0, edges = 0;

	for (size_t i = vp_start; i < vp_end; ++i)
	{
		const Eigen::Vector3f c = vp_positions[i];
		const Eigen::Vector3f a = vp_orientation_vec[i];

		// 视锥的轴对齐包围盒（盒 ⊇ 锥：只会多取，绝不漏取）
		const Eigen::Vector3f up = (std::abs(a.z()) < 0.9f)
			? Eigen::Vector3f(0.f, 0.f, 1.f)
			: Eigen::Vector3f(1.f, 0.f, 0.f);
		Eigen::Vector3f e1 = a.cross(up);
		if (e1.norm() < 1e-6f)
		{
			continue;
		}
		e1.normalize();
		const Eigen::Vector3f e2 = a.cross(e1);
		const Eigen::Vector3f tip = c + a * dmax;

		Eigen::Vector3f lo = c;
		Eigen::Vector3f hi = c;
		for (int sx = -1; sx <= 1; sx += 2)
		{
			for (int sy = -1; sy <= 1; sy += 2)
			{
				const Eigen::Vector3f q = tip + e1 * (sx * rad) + e2 * (sy * rad);
				lo = lo.cwiseMin(q);
				hi = hi.cwiseMax(q);
			}
		}

		voxel_surface_.queryBox(lo, hi, cand);
		tested += static_cast<long long>(cand.size());

		for (int t : cand)
		{
			const Eigen::Vector3f d = voxel_surface_.position(t) - c;
			const float dist2 = d.squaredNorm();
			if (dist2 > dmax2 || dist2 < 1e-8f)
			{
				continue;
			}
			const float dist = std::sqrt(dist2);
			const Eigen::Vector3f u = d / dist;
			if (a.dot(u) < cos_fov)                       // 视场角（相机轴）
			{
				continue;
			}
			if (mesh_surface_normals[t].dot(-u) < cos_inc)  // 入射角（该体素自己的法线）
			{
				continue;
			}
			gated++;
			if (is_occluded(c, voxel_surface_.position(t)))
			{
				continue;
			}
			vp_to_mesh_map[i].push_back(t);
			if (save_voxel_to_vp_map)
			{
				mesh_to_vp_map[t].push_back(static_cast<int>(i));
			}
			edges++;
		}
	}

	tested_out = tested;
	gated_out = gated;
	edges_out = edges;
}

void InspectionPlanner::determine_visibility_voxels(bool save_voxel_to_vp_map)
{
	RCLCPP_INFO(this->get_logger(), "Calculating visibility for vps (voxel-based)");
	const auto start_time = this->now();

	mesh_to_vp_map.assign(target_count_, {});
	vp_to_mesh_map.assign(vp_positions.size(), {});

	long long tested = 0, gated = 0, edges = 0;
	compute_visibility_range(0, vp_positions.size(), save_voxel_to_vp_map, tested, gated, edges);

	RCLCPP_INFO_STREAM(this->get_logger(), "Time to calc visibility: " << this->now().seconds() - start_time.seconds());
	RCLCPP_INFO_STREAM(this->get_logger(), "candidates " << tested
		<< " | passed geometry " << gated
		<< " | occluded " << (gated - edges)
		<< " | visibility edges " << edges);
}

bool InspectionPlanner::greedy_select_voxels(double &coverage_out)
{
	const int V = static_cast<int>(vp_positions.size());
	const int T = target_count_;
	const int r = std::max(1, static_cast<int>(min_view_redundancy_));

	vp_keep.assign(V, false);
	std::vector<int> cover_count(T, 0);

	// 懒贪心：堆里只存上一次算的增益，弹出时重算；增益单调不增，结果与逐轮贪心一致
	std::priority_queue<std::pair<int, int>> heap;
	int see_nothing = 0;
	for (int v = 0; v < V; ++v)
	{
		if (vp_to_mesh_map[v].empty())
		{
			see_nothing++;  // 看不到任何体素的视点直接丢弃，不再像旧实现那样无条件保留
			continue;
		}
		heap.push({static_cast<int>(vp_to_mesh_map[v].size()), v});
	}

	int selected = 0;
	while (!heap.empty())
	{
		const std::pair<int, int> top = heap.top();
		heap.pop();
		const int v = top.second;

		int true_gain = 0;
		for (int t : vp_to_mesh_map[v])
		{
			if (cover_count[t] < r)
			{
				true_gain++;
			}
		}
		if (true_gain == 0)
		{
			continue;
		}
		if (true_gain != top.first)
		{
			heap.push({true_gain, v});
			continue;
		}

		vp_keep[v] = true;
		selected++;
		for (int t : vp_to_mesh_map[v])
		{
			if (cover_count[t] < r)
			{
				cover_count[t]++;
			}
		}
	}

	// 冗余修剪：某视点覆盖的每个目标都还有 > r 个视点在看着，就可以删掉
	int removed = 0;
	for (int v = V - 1; v >= 0; --v)
	{
		if (!vp_keep[v])
		{
			continue;
		}
		bool can_remove = true;
		for (int t : vp_to_mesh_map[v])
		{
			if (cover_count[t] <= r)
			{
				can_remove = false;
				break;
			}
		}
		if (!can_remove)
		{
			continue;
		}
		vp_keep[v] = false;
		removed++;
		for (int t : vp_to_mesh_map[v])
		{
			cover_count[t]--;
		}
	}

	int covered = 0;
	long long sum = 0;
	for (int t = 0; t < T; ++t)
	{
		if (cover_count[t] > 0)
		{
			covered++;
			sum += cover_count[t];
		}
	}
	coverage_out = (T > 0) ? static_cast<double>(covered) / T : 0.0;

	RCLCPP_INFO_STREAM(this->get_logger(), "Greedy: candidates " << V
		<< " (see-nothing " << see_nothing << ") -> selected " << selected
		<< " -> after redundancy trim " << (selected - removed));
	RCLCPP_INFO_STREAM(this->get_logger(), "Coverage (voxel): " << covered << " / " << T
		<< " = " << (coverage_out * 100.0) << " % | uncovered " << (T - covered)
		<< " | mean redundancy " << (covered ? static_cast<double>(sum) / covered : 0.0));
	return true;
}

bool InspectionPlanner::is_collision(Eigen::Vector3f point) const
{
	if (point.z() < min_height_ || point.z() > max_height_) // min_distance
	{
		return true;
	}

	// ESDF 版：一次查询覆盖"在机体内"(sdf<0) 与"离表面太近"(sdf<min_distance)
	if (!esdf_.empty())
	{
		return esdf_.signedDistance(point) < static_cast<float>(min_distance_);
	}

	// 兜底：ESDF 未加载时沿用原逐面距离
	for (size_t j = 0; j < mesh->size(); j++)
	{
		// Check endpoints for being close to the mesh
		const mesh_utils::Triangle& triangle = (*mesh)[j];
		if (mesh_utils::point_to_triangle_distance(point, triangle) < min_distance_)
		{
			return true;
		}
	}
	return false;
}

// Checks for collisions of a line segment between index vp_i and vp_j of the vp_positions
bool InspectionPlanner::is_collision(int vp_i, int vp_j) const
{
	// TODO RRT*, especially for nodes that have no connections
	// Could use BVH, Octree, or k-d tree to speed up, octomap TODO BVH if need to save time or later.
	Eigen::Vector3f first_state = vp_positions[vp_i];
	Eigen::Vector3f last_state = vp_positions[vp_j];

	// Check for collision with ground
	if (first_state.z() < min_height_ || last_state.z() < min_height_
		|| first_state.z() > max_height_ || last_state.z() > max_height_)
	{
		return true;
	}

	// Check mesh
	// ESDF 版：沿航段取样 sdf，最小值 < min_distance 即视为碰撞
	// （内部为负，因此"穿进机体"和"擦着蒙皮飞"由同一个判据覆盖，不再逐面求距离）
	if (!esdf_.empty())
	{
		return esdf_.segmentBelow(first_state, last_state, static_cast<float>(min_distance_));
	}

	for (size_t j = 0; j < mesh->size(); j++)
	{
		const mesh_utils::Triangle& triangle = (*mesh)[j];
		// Could technically not check the endpoints because they are already checked
		if (mesh_utils::point_to_triangle_distance(first_state, triangle) < min_distance_ ||
			mesh_utils::point_to_triangle_distance(last_state, triangle) < min_distance_ ||
			mesh_utils::closest_distance_between_segments(first_state, last_state, triangle.vertices[0], triangle.vertices[1]) < min_distance_ ||
			mesh_utils::closest_distance_between_segments(first_state, last_state, triangle.vertices[1], triangle.vertices[2]) < min_distance_ ||
			mesh_utils::closest_distance_between_segments(first_state, last_state, triangle.vertices[2], triangle.vertices[0]) < min_distance_)
		{
			return true;
		}
	}
	return false;
}

bool InspectionPlanner::is_occluded(const Eigen::Vector3f &from, const Eigen::Vector3f &to, int skip_face) const
{
	// ESDF 版：沿射线步进，进入实体内部（sdf<0）即判为遮挡。
	// 末端 2 个体素跳过——目标点本身贴在机体表面上，不跳过会让每条视线都"撞到自己"。
	if (!esdf_.empty())
	{
		return esdf_.segmentBelow(from, to, 0.f, 2.f * esdf_.pitch());
	}

	// 兜底：原逐面求交
	for (size_t l = 0; l < mesh->size(); ++l)
	{
		if (static_cast<int>(l) == skip_face)
		{
			continue;
		}
		if (mesh_utils::segment_intersects_triangle(from, to, (*mesh)[l]))
		{
			return true;
		}
	}
	return false;
}

bool InspectionPlanner::solve_tsp()
{
	// TODO fix bnb or find better solver. Greedy can allow collisions, and hc isn't able to fix sometimes
	RCLCPP_INFO(this->get_logger(), "Starting TSP");
	auto start_time = this->now();
	double collision_cost = 999999;
	// Create vector of kept vp indexes to map (TODO swap out when switch to pointers)
	std::vector<int> kept_vp_indexes;
	for (size_t i = 0; i < vp_keep.size(); i++)
	{
		if (vp_keep[i])
		{
			kept_vp_indexes.push_back(i);
		}
	}
	// Compute distance matrix
	std::vector<std::vector<double>> distance;
	distance.resize(kept_vp_indexes.size());
	for (size_t i = 0; i < kept_vp_indexes.size(); i++)
	{
		distance[i].resize(kept_vp_indexes.size());
		for (size_t j = 0; j <= i; j++) // Only iterate up to i
		{
			if (!is_collision(kept_vp_indexes[i], kept_vp_indexes[j]))
			{
				double dist = (vp_positions[kept_vp_indexes[i]] - vp_positions[kept_vp_indexes[j]]).norm();
				distance[i][j] = dist;
				distance[j][i] = dist;
			}
			else
			{
				distance[i][j] = collision_cost;
				distance[j][i] = collision_cost;
			}
		}
	}

	RCLCPP_INFO_STREAM(this->get_logger(), "Time to calc distances: " << this->now().seconds() - start_time.seconds()); 
	start_time = this->now();
	// check for the case where none can connect to a node
	std::vector<size_t> rows_to_remove;
	for (size_t i = 0; i < distance.size(); i++)
	{
		bool all_collision = true;
		for (size_t j = 0; j < distance.size(); j++) // Only iterate up to i
		{
			if (distance[i][j] < collision_cost)
			{
				all_collision = false;
				break;
			}
		}
		if (all_collision)
		{
			// remove from keep list and remove from distance matrix
			rows_to_remove.push_back(i);
			vp_keep[kept_vp_indexes[i]] = false;
		}
	}

	if (rows_to_remove.size() > 0)
	{
		RCLCPP_WARN_STREAM(this->get_logger(), "Removing " 
			<< rows_to_remove.size() << " vps because no vps connect to them in a straight line\n"
			<< "Could be due to geometry or vp being inside the mesh."); // TODO these viewpoints should have been made differently so this doesn't happen.
		
		// Remove rows from distance matrix
		for (size_t i = 0; i < rows_to_remove.size(); i++)
		{

			distance.erase(distance.begin() + rows_to_remove[i] - i);
			kept_vp_indexes.erase(kept_vp_indexes.begin() + rows_to_remove[i] - i);
		}
		// Remove columns from distance matrix
		for (size_t i = 0; i < rows_to_remove.size(); i++)
		{
			for (size_t j = 0; j < distance.size(); j++)
			{
				distance[j].erase(distance[j].begin() + rows_to_remove[i] - i);
			}
		}
	}
	
	// Solve TSP
	RCLCPP_INFO_STREAM(this->get_logger(), "TSP solver method: " << tsp_method_); 
	std::vector<int> tsp_index_order;
	if (tsp_method_ == "ortools")
	{
		std::vector<std::vector<int>> distance_int;
		double double_to_int_scale = 1000;
		distance_int.resize(distance.size());
		for (size_t i = 0; i < distance.size(); i++)
		{
			distance_int[i].resize(distance.size());
			for (size_t j = 0; j <= i; j++) // Only iterate up to i
			{
				distance_int[i][j] = distance[i][j] * double_to_int_scale;
				distance_int[j][i] = distance[j][i] * double_to_int_scale;
			}
		}
		tsp_index_order = operations_research::Tsp(distance_int, tsp_solver_allowed_time_, this->get_logger());
	}
	else
	{
		RCLCPP_ERROR(this->get_logger(), "VP sampling failed");
		return false;
	}

	std::ostringstream oss;
	for (size_t i = 0; i < tsp_index_order.size(); i++)
	{
		oss << tsp_index_order[i] << ",";
	}
	RCLCPP_DEBUG_STREAM(this->get_logger(), oss.str());
	
	// Map indexes to true vp index and set 
	for (size_t i = 0; i < tsp_index_order.size(); i++)
	{
		final_path.push_back(kept_vp_indexes[tsp_index_order[i]]);
	}
	RCLCPP_INFO_STREAM(this->get_logger(), "Time to solve TSP: " << this->now().seconds() - start_time.seconds()); 

	// Visualize final path
	if (final_path.size() > 0 && this->visualize_mesh_)
	{
		final_path_publisher_->publish(this->create_path_msg());
		RCLCPP_DEBUG(this->get_logger(), "Publishing final path as nav_msgs/Path");
	}

	return true;
}

void InspectionPlanner::export_to_yaml()
{
	std::string file_name = ament_index_cpp::get_package_share_directory("aerial_inspection_planner") + "/inspection_path.yaml";
	std::fstream oss(file_name, std::ios::out);

	if (!oss.is_open()) {
        RCLCPP_ERROR_STREAM(rclcpp::get_logger("export_to_file"), "Failed to open file: " << file_name);
        return;
    }

	oss << "/drone_names: ['icarus']\n\n";
	oss << "# Icarus Drone\n/icarus:\n  properties:\n    use_sim: True\n  pose:";
	oss << "\n    initial:\n      position:\n        x: 2.5\n        y: -2.5\n        z: 2.0"; // TODO udpate initial position?? z position?
	oss << "\n      orientation:\n        roll: 0.0\n        pitch: 0.0\n        yaw: 0.0";
	oss << "\n  waypoints: [";

	for (size_t j = 0; j < final_path.size(); ++j)
	{
		Eigen::Vector3f curr_point = vp_positions[final_path[j]];
		Eigen::Vector3f curr_orient = vp_orientation_vec[final_path[j]];
		if (j != 0)
		{
			oss << ",\n              ";
		}
		double yaw = mesh_utils::vector_to_yaw(curr_orient);
		oss << "[" << curr_point.x() 
			<< ", " << curr_point.y() 
			<< ", " << curr_point.z()
			<< ", " << yaw 
			<< "]";
	}
	oss << "]";
	oss.close();
	RCLCPP_INFO_STREAM(this->get_logger(), "Finishing export to csv file: " << file_name);

	// 另存完整姿态：原格式只有 yaw，俯视相机的朝向无法复现
	const std::string pose_file =
		ament_index_cpp::get_package_share_directory("aerial_inspection_planner") + "/inspection_path_poses.yaml";
	std::fstream pf(pose_file, std::ios::out);
	if (pf.is_open())
	{
		pf << "# [x, y, z, yaw, pitch]  m / rad | camera axis = -surface_normal, roll = 0\n";
		pf << "# pitch > 0 means the optical axis points downward\n";
		pf << "waypoints_pose: [";
		for (size_t j = 0; j < final_path.size(); ++j)
		{
			const Eigen::Vector3f p = vp_positions[final_path[j]];
			const Eigen::Vector3f o = vp_orientation_vec[final_path[j]];
			const double yaw = std::atan2(o.y(), o.x());
			const double pitch = std::asin(std::min(1.f, std::max(-1.f, -o.z())));
			if (j != 0)
			{
				pf << ",\n              ";
			}
			pf << "[" << p.x() << ", " << p.y() << ", " << p.z()
			   << ", " << yaw << ", " << pitch << "]";
		}
		pf << "]";
		pf.close();
		RCLCPP_INFO_STREAM(this->get_logger(), "Finishing export poses to: " << pose_file);
	}
}


void InspectionPlanner::plan()
{
	RCLCPP_WARN(this->get_logger(), "Starting New Plan!");
	auto start_time = this->now();
	// Process stl file to mesh
	// 体素口径下三角面不再是任何几何判据的来源，仅保留读入供 RViz 观察；mesh_name:=none 可完全跳过
	RCLCPP_DEBUG(this->get_logger(), "Converting STL to Mesh");
	this->mesh = std::make_unique<std::vector<mesh_utils::Triangle>>();
	if (mesh_name_ == "none")
	{
		RCLCPP_INFO(this->get_logger(), "mesh_name=none — 跳过 STL，几何全部来自 ESDF");
	}
	else
	{
		this->mesh = mesh_utils::readSTLfile(
			ament_index_cpp::get_package_share_directory(
				"aerial_inspection_planner") + "/data/meshes/" + mesh_name_ + ".stl", this->get_logger());
		if (this->mesh->size() == 0)
		{
			RCLCPP_ERROR(this->get_logger(), "STL error. Exiting");
			return;
		}
	}

	// 加载 ESDF：一次查询同时给出"在不在内部"和"离表面多远"
	{
		const std::string esdf_path =
			ament_index_cpp::get_package_share_directory("aerial_inspection_planner") +
			"/data/esdf/" + esdf_name_;
		if (esdf_.load(esdf_path))
		{
			RCLCPP_INFO_STREAM(this->get_logger(), "Loaded ESDF: " << esdf_path
				<< " grid " << esdf_.nx() << "x" << esdf_.ny() << "x" << esdf_.nz()
				<< " @ " << esdf_.pitch() << " m");
		}
		else
		{
			RCLCPP_WARN(this->get_logger(),
				("Failed to load ESDF from " + esdf_path + " — falling back to legacy parity + per-face distance").c_str());
		}
	}
	// 由 ESDF 派生"外表面体素集"：既是覆盖目标，也是候选视点的来源
	target_count_ = static_cast<int>(mesh->size());
	voxel_mode_ = false;
	if (!esdf_.empty() && voxel_coverage_)
	{
		const auto t_build = this->now();
		voxel_surface_.build(esdf_, 0.5);
		if (!voxel_surface_.empty())
		{
			voxel_mode_ = true;
			target_count_ = voxel_surface_.size();
			RCLCPP_INFO_STREAM(this->get_logger(), "Surface voxels: " << target_count_
				<< " (build " << this->now().seconds() - t_build.seconds() << " s) — coverage unit = voxel");
		}
	}
	if (!voxel_mode_)
	{
		RCLCPP_WARN(this->get_logger(), "Voxel coverage unavailable — fallback to triangle coverage");
	}

	// Visualize mesh
	if (this->visualize_mesh_ && mesh)
	{
		visualization_msgs::msg::Marker marker = this->create_mesh_visualization_msg();
		RCLCPP_INFO(this->get_logger(), "Visualizing Mesh. Waiting for 3 seconds for Rviz to start...");
		rclcpp::sleep_for(std::chrono::seconds{3});
		// RCLCPP_INFO(this->get_logger(), "Publishing the mesh visualization!");
		mesh_publisher_->publish(marker);
	}

	// Process mesh file to VPs
	bool sampling_success = false;
	if (planner_type_ == "iterative")
	{
		sampling_success = this->mesh_to_iterative_vps();
	}
	else if (planner_type_ == "greedy")
	{
		sampling_success = this->mesh_to_greedy_vps();
	}
	else
	{
		RCLCPP_ERROR(this->get_logger(), "planner_type doesn't match existing method");
		return;
	}
	
	if (!sampling_success)
	{
		RCLCPP_ERROR(this->get_logger(), "VP sampling failed");
		return;
	}


	// Process VPs to graph or directly optimize
	// Find path between vps
	RCLCPP_INFO(this->get_logger(), "**Solving for flight path**");
	bool success_tsp = this->solve_tsp(); 
	if (!success_tsp || final_path.size() == 0)
	{
		RCLCPP_ERROR_STREAM(this->get_logger(), "TSP failed? Path size: " << final_path.size());
		return;
	}

	double path_length = 0;
	Eigen::Vector3f prev_vp_pos = vp_positions[final_path[0]];
	for (size_t j = 1; j < final_path.size(); ++j)
	{
		Eigen::Vector3f cur_vp_pos = vp_positions.at(final_path[j]);
		path_length += (prev_vp_pos - cur_vp_pos).norm();
		prev_vp_pos = cur_vp_pos;
	}
	RCLCPP_INFO_STREAM(this->get_logger(), "Final path length: " << path_length);
    if (path_length > 999999)
    {
        RCLCPP_WARN(this->get_logger(), "!Path has collision with object! A possible solution is to increase time to solve.");
    }
	
	RCLCPP_WARN(this->get_logger(), "Finished making plan!");
	RCLCPP_INFO_STREAM(this->get_logger(), "Total Time: " << this->now().seconds() - start_time.seconds()); 

	if (export_to_yaml_)
	{
		RCLCPP_INFO_STREAM(this->get_logger(), "Exporting to CSV...");
		this->export_to_yaml();
	}
	if (!dump_dir_.empty())
	{
		this->dump_plan_data();
	}

	return;
}

// 离线分析用落盘：表面体素 / 候选视点 / 可见性 CSR / 选点结果。仅在 dump_dir 非空时调用。
void InspectionPlanner::dump_plan_data()
{
	namespace fs = std::filesystem;
	std::error_code ec;
	fs::create_directories(dump_dir_, ec);
	const std::string dir = dump_dir_ + "/";
	auto writeBin = [&](const std::string &name, const void *data, size_t bytes) {
		std::ofstream f(dir + name, std::ios::binary);
		f.write(reinterpret_cast<const char *>(data), static_cast<std::streamsize>(bytes));
	};

	const int T = voxel_surface_.size();
	const int V = static_cast<int>(vp_positions.size());

	std::vector<float> buf;
	buf.resize(static_cast<size_t>(T) * 3);
	for (int t = 0; t < T; ++t)
	{
		const Eigen::Vector3f &p = voxel_surface_.position(t);
		buf[3 * t] = p.x(); buf[3 * t + 1] = p.y(); buf[3 * t + 2] = p.z();
	}
	writeBin("surface_pos.f32", buf.data(), buf.size() * sizeof(float));

	for (int t = 0; t < T; ++t)
	{
		const Eigen::Vector3f &n = voxel_surface_.normal(t);
		buf[3 * t] = n.x(); buf[3 * t + 1] = n.y(); buf[3 * t + 2] = n.z();
	}
	writeBin("surface_nrm.f32", buf.data(), buf.size() * sizeof(float));

	buf.resize(static_cast<size_t>(V) * 3);
	for (int v = 0; v < V; ++v)
	{
		const Eigen::Vector3f &p = vp_positions[v];
		buf[3 * v] = p.x(); buf[3 * v + 1] = p.y(); buf[3 * v + 2] = p.z();
	}
	writeBin("vp_pos.f32", buf.data(), buf.size() * sizeof(float));

	for (int v = 0; v < V; ++v)
	{
		const Eigen::Vector3f &a = vp_orientation_vec[v];
		buf[3 * v] = a.x(); buf[3 * v + 1] = a.y(); buf[3 * v + 2] = a.z();
	}
	writeBin("vp_axis.f32", buf.data(), buf.size() * sizeof(float));

	std::vector<int32_t> offsets(static_cast<size_t>(V) + 1, 0);
	for (int v = 0; v < V; ++v)
	{
		offsets[v + 1] = offsets[v] + static_cast<int32_t>(vp_to_mesh_map[v].size());
	}
	writeBin("vis_offsets.i32", offsets.data(), offsets.size() * sizeof(int32_t));
	std::vector<int32_t> targets;
	targets.reserve(static_cast<size_t>(offsets[V]));
	for (int v = 0; v < V; ++v)
	{
		for (int t : vp_to_mesh_map[v])
		{
			targets.push_back(static_cast<int32_t>(t));
		}
	}
	writeBin("vis_targets.i32", targets.data(), targets.size() * sizeof(int32_t));

	std::vector<uint8_t> keep(static_cast<size_t>(V), 0);
	for (int v = 0; v < V && v < static_cast<int>(vp_keep.size()); ++v)
	{
		keep[v] = vp_keep[v] ? 1 : 0;
	}
	writeBin("vp_keep.u8", keep.data(), keep.size());

	std::vector<int32_t> path(final_path.begin(), final_path.end());
	writeBin("final_path.i32", path.data(), path.size() * sizeof(int32_t));

	RCLCPP_INFO_STREAM(this->get_logger(), "Dumped plan data to " << dump_dir_
		<< " | T=" << T << " V=" << V << " edges=" << offsets[V] << " path=" << path.size());
}

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	auto planner_node = std::make_shared<InspectionPlanner>();
	planner_node->plan();
	// rclcpp::spin(planner_node);
	rclcpp::shutdown();
	return 0;
}