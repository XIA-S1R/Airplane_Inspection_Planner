#pragma once
#include <vector>
#include <Eigen/Dense>
#include "aerial_inspection_planner/esdf_grid.hpp"

/**
 * 由 ESDF 派生的"外表面体素集"，作为覆盖目标与候选视点的唯一来源。
 *
 *  - 表面体素 = 实心且 6-邻域中存在自由体素（即体素并集的外表面；
 *    部件内部的封闭空腔在填实时已消失，因此不存在"内表面"）
 *  - 法线取 ∇sdf（sdf 外正内负 → 梯度朝外），只用于方向，不需要归一化前的模长
 *  - 附 0.5 m 粗格索引（CSR），用于把候选从 O(S) 降到视锥 AABB 内的 O(K)
 */
class VoxelSurface
{
public:
	void build(const EsdfGrid &esdf, double bucket = 0.5);

	bool empty() const { return pos_.empty(); }
	int size() const { return static_cast<int>(pos_.size()); }

	const Eigen::Vector3f &position(int i) const { return pos_[i]; }
	const Eigen::Vector3f &normal(int i) const { return nrm_[i]; }

	/** 收集 AABB 内的表面体素索引（保守超集，可能多取，绝不漏取） */
	void queryBox(const Eigen::Vector3f &lo, const Eigen::Vector3f &hi, std::vector<int> &out) const;

private:
	std::vector<Eigen::Vector3f> pos_;
	std::vector<Eigen::Vector3f> nrm_;

	double bucket_ = 0.5;
	Eigen::Vector3f origin_ = Eigen::Vector3f::Zero();
	int bx_ = 0, by_ = 0, bz_ = 0;

	// 粗格 CSR：把表面体素按所在格排序后压平
	std::vector<int> cell_key_;
	std::vector<int> cell_start_;
	std::vector<int> items_;
};
