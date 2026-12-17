#include "aerial_inspection_planner/esdf_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace
{
template <typename T>
bool readPod(std::ifstream &f, T &v)
{
	f.read(reinterpret_cast<char *>(&v), sizeof(T));
	return static_cast<bool>(f);
}
}  // namespace

bool EsdfGrid::load(const std::string &path)
{
	std::ifstream f(path, std::ios::binary);
	if (!f)
	{
		return false;
	}

	char magic[4] = {0, 0, 0, 0};
	f.read(magic, 4);
	if (std::strncmp(magic, "ESDF", 4) != 0)
	{
		return false;
	}

	int32_t version = 0;
	readPod(f, version);
	readPod(f, nx_);
	readPod(f, ny_);
	readPod(f, nz_);
	readPod(f, pitch_);

	float ox = 0.f, oy = 0.f, oz = 0.f;
	readPod(f, ox);
	readPod(f, oy);
	readPod(f, oz);
	origin_ = Eigen::Vector3f(ox, oy, oz);

	const size_t n = static_cast<size_t>(nx_) * static_cast<size_t>(ny_) * static_cast<size_t>(nz_);
	if (n == 0)
	{
		return false;
	}

	sdf_.resize(n);
	f.read(reinterpret_cast<char *>(sdf_.data()), static_cast<std::streamsize>(n * sizeof(float)));

	pid_.resize(n);
	f.read(reinterpret_cast<char *>(pid_.data()), static_cast<std::streamsize>(n * sizeof(uint8_t)));

	return static_cast<bool>(f) || f.eof();
}

float EsdfGrid::signedDistance(const Eigen::Vector3f &p) const
{
	if (sdf_.empty())
	{
		return 1e3f;  // 未加载：一律当作"很远"，由调用方兜底
	}

	const Eigen::Vector3f q = (p - origin_) / pitch_;
	int i0 = static_cast<int>(std::floor(q.x()));
	int j0 = static_cast<int>(std::floor(q.y()));
	int k0 = static_cast<int>(std::floor(q.z()));

	const float fx = q.x() - static_cast<float>(i0);
	const float fy = q.y() - static_cast<float>(j0);
	const float fz = q.z() - static_cast<float>(k0);

	i0 = std::min(std::max(i0, 0), nx_ - 1);
	j0 = std::min(std::max(j0, 0), ny_ - 1);
	k0 = std::min(std::max(k0, 0), nz_ - 1);
	const int i1 = std::min(i0 + 1, nx_ - 1);
	const int j1 = std::min(j0 + 1, ny_ - 1);
	const int k1 = std::min(k0 + 1, nz_ - 1);

	const float c000 = sdf_[idx(i0, j0, k0)];
	const float c100 = sdf_[idx(i1, j0, k0)];
	const float c010 = sdf_[idx(i0, j1, k0)];
	const float c110 = sdf_[idx(i1, j1, k0)];
	const float c001 = sdf_[idx(i0, j0, k1)];
	const float c101 = sdf_[idx(i1, j0, k1)];
	const float c011 = sdf_[idx(i0, j1, k1)];
	const float c111 = sdf_[idx(i1, j1, k1)];

	const float c00 = c000 * (1.f - fx) + c100 * fx;
	const float c10 = c010 * (1.f - fx) + c110 * fx;
	const float c01 = c001 * (1.f - fx) + c101 * fx;
	const float c11 = c011 * (1.f - fx) + c111 * fx;
	const float c0 = c00 * (1.f - fy) + c10 * fy;
	const float c1 = c01 * (1.f - fy) + c11 * fy;

	return c0 * (1.f - fz) + c1 * fz;
}

bool EsdfGrid::segmentBelow(const Eigen::Vector3f &a, const Eigen::Vector3f &b,
                            float stop_below, float skip_tail) const
{
	if (sdf_.empty())
	{
		return false;
	}

	const Eigen::Vector3f d = b - a;
	const float len = d.norm();
	if (len < 1e-6f)
	{
		return signedDistance(a) < stop_below;
	}

	// 目标点贴在表面上，末端留出 skip_tail 不参与判定
	const float usable = len - std::max(0.f, skip_tail);
	if (usable <= 0.f)
	{
		return false;
	}

	// 步长取半个体素：低于该尺度的结构在体素化时已不存在，再细也测不到
	const float step = 0.5f * pitch_;
	int n = static_cast<int>(std::ceil(usable / step));
	n = std::max(2, std::min(n, 4096));
	const float dt = usable / static_cast<float>(n);
	const Eigen::Vector3f dir = d / len;

	for (int s = 0; s <= n; ++s)
	{
		if (signedDistance(a + dir * (dt * static_cast<float>(s))) < stop_below)
		{
			return true;  // 命中即早退
		}
	}
	return false;
}

Eigen::Vector3f EsdfGrid::gradient(const Eigen::Vector3f &p) const
{
	if (sdf_.empty())
	{
		return Eigen::Vector3f(0.f, 0.f, 1.f);
	}
	const float h = pitch_;
	const Eigen::Vector3f gx = p + Eigen::Vector3f(h, 0.f, 0.f);
	const Eigen::Vector3f gy = p + Eigen::Vector3f(0.f, h, 0.f);
	const Eigen::Vector3f gz = p + Eigen::Vector3f(0.f, 0.f, h);
	Eigen::Vector3f g(
		(signedDistance(gx) - signedDistance(p - Eigen::Vector3f(h, 0.f, 0.f))) / (2.f * h),
		(signedDistance(gy) - signedDistance(p - Eigen::Vector3f(0.f, h, 0.f))) / (2.f * h),
		(signedDistance(gz) - signedDistance(p - Eigen::Vector3f(0.f, 0.f, h))) / (2.f * h));
	if (g.norm() < 1e-6f)
	{
		return Eigen::Vector3f(0.f, 0.f, 1.f);
	}
	return g.normalized();
}

uint8_t EsdfGrid::partId(const Eigen::Vector3f &p) const
{
	if (pid_.empty())
	{
		return 0;
	}
	const Eigen::Vector3f q = (p - origin_) / pitch_;
	int i = std::min(std::max(static_cast<int>(std::floor(q.x())), 0), nx_ - 1);
	int j = std::min(std::max(static_cast<int>(std::floor(q.y())), 0), ny_ - 1);
	int k = std::min(std::max(static_cast<int>(std::floor(q.z())), 0), nz_ - 1);
	return pid_[idx(i, j, k)];
}
