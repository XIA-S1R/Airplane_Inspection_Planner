#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include <Eigen/Dense>

/**
 * ESDF（欧氏有符号距离场）查询
 *  - 数据由 build_esdf.py 从 AC3D 部件离线生成（0.1 m 体素）
 *  - signedDistance() 外正内负，单位米，三线性插值
 *  - 一个查询同时表达原实现里的"碰不碰"和"在不在内部"两个判定
 */
class EsdfGrid
{
public:
	bool load(const std::string &path);
	bool empty() const { return sdf_.empty(); }

	int nx() const { return nx_; }
	int ny() const { return ny_; }
	int nz() const { return nz_; }
	float pitch() const { return pitch_; }
	const Eigen::Vector3f &origin() const { return origin_; }

	/** 外部为正、内部为负；超出网格时按边界值外推 */
	float signedDistance(const Eigen::Vector3f &p) const;
	/** 最近部件的编号（0 = 自由空间/内部填充） */
	uint8_t partId(const Eigen::Vector3f &p) const;

	/** 原始体素数组（C 序：k*nx*ny + j*nx + i），供体素级模块直接扫描 */
	const std::vector<float> &rawSdf() const { return sdf_; }

	/** sdf 梯度（中心差分，单位化）：外正内负，因此恒指向"更空旷"的一侧 */
	Eigen::Vector3f gradient(const Eigen::Vector3f &p) const;

	/**
	 * 线段 a->b 之间是否存在 sdf 低于 stop_below 的位置（命中即早退）。
	 *
	 * 同一个原语覆盖两种判定，只是阈值不同：
	 *   - 航段碰撞：stop_below = min_distance   （内部为负，因此也包含"穿机体"）
	 *   - 视线遮挡：stop_below = 0              （进入实体内部即被挡）
	 *
	 * skip_tail: 末端跳过多少米。目标点贴在机体表面上，其所在体素本就是实体，
	 *            不跳过会把每一根射线都判成遮挡。
	 */
	bool segmentBelow(const Eigen::Vector3f &a, const Eigen::Vector3f &b,
	                  float stop_below, float skip_tail = 0.f) const;

private:
	int nx_ = 0, ny_ = 0, nz_ = 0;
	float pitch_ = 0.1f;
	Eigen::Vector3f origin_ = Eigen::Vector3f::Zero();
	std::vector<float> sdf_;
	std::vector<uint8_t> pid_;

	inline size_t idx(int i, int j, int k) const
	{
		return static_cast<size_t>(k) * nx_ * ny_ + static_cast<size_t>(j) * nx_ + static_cast<size_t>(i);
	}
};
