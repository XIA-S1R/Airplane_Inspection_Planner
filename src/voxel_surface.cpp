#include "aerial_inspection_planner/voxel_surface.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

void VoxelSurface::build(const EsdfGrid &esdf, double bucket)
{
	pos_.clear();
	nrm_.clear();
	cell_key_.clear();
	cell_start_.clear();
	items_.clear();

	if (esdf.empty())
	{
		return;
	}

	const int nx = esdf.nx();
	const int ny = esdf.ny();
	const int nz = esdf.nz();
	const float pitch = esdf.pitch();
	const std::vector<float> &raw = esdf.rawSdf();
	origin_ = esdf.origin();
	bucket_ = (bucket > 1e-6) ? bucket : 0.5;

	const size_t plane = static_cast<size_t>(nx) * static_cast<size_t>(ny);
	auto at = [&](int i, int j, int k) -> float { return raw[static_cast<size_t>(k) * plane + static_cast<size_t>(j) * nx + i]; };
	auto solid = [&](int i, int j, int k) -> bool
	{
		if (i < 0 || j < 0 || k < 0 || i >= nx || j >= ny || k >= nz)
		{
			return false;
		}
		return at(i, j, k) < 0.f;
	};

	// 1) 收集外表面体素（实心 + 6-邻域存在自由）
	struct Cell { int i, j, k; };
	std::vector<Cell> cells;
	cells.reserve(static_cast<size_t>(nx) * ny);
	for (int k = 0; k < nz; ++k)
	{
		for (int j = 0; j < ny; ++j)
		{
			for (int i = 0; i < nx; ++i)
			{
				if (!solid(i, j, k))
				{
					continue;
				}
				if (!solid(i - 1, j, k) || !solid(i + 1, j, k) ||
					!solid(i, j - 1, k) || !solid(i, j + 1, k) ||
					!solid(i, j, k - 1) || !solid(i, j, k + 1))
				{
					cells.push_back({i, j, k});
				}
			}
		}
	}

	const size_t n = cells.size();
	if (n == 0)
	{
		return;
	}
	pos_.resize(n);
	nrm_.resize(n);

	// 2) 位置 + 法线（中心差分，边界退化为单侧）
	for (size_t s = 0; s < n; ++s)
	{
		const int i = cells[s].i;
		const int j = cells[s].j;
		const int k = cells[s].k;
		pos_[s] = Eigen::Vector3f(origin_.x() + i * pitch, origin_.y() + j * pitch, origin_.z() + k * pitch);

		const int im = std::max(i - 1, 0), ip = std::min(i + 1, nx - 1);
		const int jm = std::max(j - 1, 0), jp = std::min(j + 1, ny - 1);
		const int km = std::max(k - 1, 0), kp = std::min(k + 1, nz - 1);
		Eigen::Vector3f g(
			(at(ip, j, k) - at(im, j, k)) / static_cast<float>((ip - im) * pitch),
			(at(i, jp, k) - at(i, jm, k)) / static_cast<float>((jp - jm) * pitch),
			(at(i, j, kp) - at(i, j, km)) / static_cast<float>((kp - km) * pitch));
		if (g.norm() < 1e-6f)
		{
			g = Eigen::Vector3f(0.f, 0.f, 1.f);
		}
		nrm_[s] = g.normalized();
	}

	// 3) 粗格索引（CSR）
	bx_ = std::max(1, static_cast<int>(std::ceil(nx * pitch / bucket_)));
	by_ = std::max(1, static_cast<int>(std::ceil(ny * pitch / bucket_)));
	bz_ = std::max(1, static_cast<int>(std::ceil(nz * pitch / bucket_)));
	const size_t plane_b = static_cast<size_t>(by_) * static_cast<size_t>(bz_);

	auto cellOf = [&](const Eigen::Vector3f &p) -> int
	{
		int cx = static_cast<int>(std::floor((p.x() - origin_.x()) / bucket_));
		int cy = static_cast<int>(std::floor((p.y() - origin_.y()) / bucket_));
		int cz = static_cast<int>(std::floor((p.z() - origin_.z()) / bucket_));
		cx = std::min(std::max(cx, 0), bx_ - 1);
		cy = std::min(std::max(cy, 0), by_ - 1);
		cz = std::min(std::max(cz, 0), bz_ - 1);
		return static_cast<int>(static_cast<size_t>(cx) * plane_b + static_cast<size_t>(cy) * bz_ + cz);
	};

	std::vector<int> order(n);
	std::iota(order.begin(), order.end(), 0);
	std::vector<int> keys(n);
	for (size_t s = 0; s < n; ++s)
	{
		keys[s] = cellOf(pos_[s]);
	}
	std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return keys[a] < keys[b]; });

	cell_key_.reserve(n);
	cell_start_.reserve(n);
	items_.resize(n);
	for (size_t s = 0; s < n; ++s)
	{
		const int src = order[s];
		items_[s] = src;
		if (s == 0 || keys[order[s]] != keys[order[s - 1]])
		{
			cell_key_.push_back(keys[src]);
			cell_start_.push_back(static_cast<int>(s));
		}
	}
	cell_start_.push_back(static_cast<int>(n));
}

void VoxelSurface::queryBox(const Eigen::Vector3f &lo, const Eigen::Vector3f &hi, std::vector<int> &out) const
{
	out.clear();
	if (items_.empty())
	{
		return;
	}

	int x0 = static_cast<int>(std::floor((lo.x() - origin_.x()) / bucket_));
	int y0 = static_cast<int>(std::floor((lo.y() - origin_.y()) / bucket_));
	int z0 = static_cast<int>(std::floor((lo.z() - origin_.z()) / bucket_));
	int x1 = static_cast<int>(std::floor((hi.x() - origin_.x()) / bucket_));
	int y1 = static_cast<int>(std::floor((hi.y() - origin_.y()) / bucket_));
	int z1 = static_cast<int>(std::floor((hi.z() - origin_.z()) / bucket_));
	x0 = std::min(std::max(x0, 0), bx_ - 1);
	x1 = std::min(std::max(x1, 0), bx_ - 1);
	y0 = std::min(std::max(y0, 0), by_ - 1);
	y1 = std::min(std::max(y1, 0), by_ - 1);
	z0 = std::min(std::max(z0, 0), bz_ - 1);
	z1 = std::min(std::max(z1, 0), bz_ - 1);

	const size_t plane_b = static_cast<size_t>(by_) * static_cast<size_t>(bz_);
	for (int cx = x0; cx <= x1; ++cx)
	{
		for (int cy = y0; cy <= y1; ++cy)
		{
			for (int cz = z0; cz <= z1; ++cz)
			{
				const int key = static_cast<int>(static_cast<size_t>(cx) * plane_b + static_cast<size_t>(cy) * bz_ + cz);
				auto it = std::lower_bound(cell_key_.begin(), cell_key_.end(), key);
				if (it == cell_key_.end() || *it != key)
				{
					continue;
				}
				const size_t cell = static_cast<size_t>(it - cell_key_.begin());
				out.insert(out.end(), items_.begin() + cell_start_[cell], items_.begin() + cell_start_[cell + 1]);
			}
		}
	}
}
