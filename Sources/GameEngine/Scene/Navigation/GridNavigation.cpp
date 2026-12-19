#include "GridNavigation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <queue>
#include <shared_mutex>
#include <stdexcept>
#include <utility>

#include "GameEngine/Components/Physics/Terrain/TerrainHeightGetter.h"
#include "GameEngine/Physics/IPhysicsApi.h"
#include "GameEngine/Physics/PhysicsApiTypes.h"
#include "GameEngine/Resources/Models/BoundingBox.h"
#include "GameEngine/Resources/Models/Model.h"
#include "Logger/Log.h"

namespace GameEngine
{
namespace
{
bool IsFiniteVec3(const vec3& value)
{
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

struct GridRange
{
    int startX{0};
    int endX{-1};
    int startZ{0};
    int endZ{-1};
};

// Converts a world-space AABB to a clamped, inclusive grid range. Returns
// false when the AABB does not intersect the navigation grid.
bool TryGetGridRange(double worldMinX, double worldMaxX, double worldMinZ, double worldMaxZ,
                     int width, int height, float cellSize, const vec3& origin, GridRange& result)
{
    if (width <= 0 || height <= 0 || !std::isfinite(cellSize) || cellSize <= 0.0f ||
        !std::isfinite(worldMinX) || !std::isfinite(worldMaxX) ||
        !std::isfinite(worldMinZ) || !std::isfinite(worldMaxZ) || !IsFiniteVec3(origin))
    {
        return false;
    }

    if (worldMinX > worldMaxX)
        std::swap(worldMinX, worldMaxX);
    if (worldMinZ > worldMaxZ)
        std::swap(worldMinZ, worldMaxZ);

    const double gridMinX = static_cast<double>(origin.x);
    const double gridMinZ = static_cast<double>(origin.z);
    const double gridMaxX = gridMinX + static_cast<double>(width) * static_cast<double>(cellSize);
    const double gridMaxZ = gridMinZ + static_cast<double>(height) * static_cast<double>(cellSize);

    if (worldMaxX < gridMinX || worldMinX > gridMaxX ||
        worldMaxZ < gridMinZ || worldMinZ > gridMaxZ)
    {
        return false;
    }

    const auto toClampedIndex = [](double worldPosition, double gridOrigin, double cell, int dimension)
    {
        const double rawIndex = std::floor((worldPosition - gridOrigin) / cell);
        if (rawIndex <= 0.0)
            return 0;
        if (rawIndex >= static_cast<double>(dimension - 1))
            return dimension - 1;
        return static_cast<int>(rawIndex);
    };

    result.startX = toClampedIndex(worldMinX, gridMinX, static_cast<double>(cellSize), width);
    result.endX   = toClampedIndex(worldMaxX, gridMinX, static_cast<double>(cellSize), width);
    result.startZ = toClampedIndex(worldMinZ, gridMinZ, static_cast<double>(cellSize), height);
    result.endZ   = toClampedIndex(worldMaxZ, gridMinZ, static_cast<double>(cellSize), height);
    return result.startX <= result.endX && result.startZ <= result.endZ;
}

template <typename IgnoredGameObjects>
bool IsCellWalkableForAgent(const std::vector<NavNode>& nodes, int width, int height, float cellSize,
                            float agentRadius, int x, int z, const IgnoredGameObjects& ignoredGameObjects)
{
    if (width <= 0 || height <= 0 || !std::isfinite(cellSize) || cellSize <= 0.0f ||
        !std::isfinite(agentRadius) || agentRadius < 0.0f ||
        x < 0 || x >= width || z < 0 || z >= height)
    {
        return false;
    }

    const size_t currentIndex = static_cast<size_t>(z) * static_cast<size_t>(width) + static_cast<size_t>(x);
    if (currentIndex >= nodes.size() || !nodes[currentIndex].IsWalkable(ignoredGameObjects))
        return false;

    // Radius == 0 preserves the original point-agent behaviour.
    if (agentRadius <= 0.0f)
        return true;

    const double cell = static_cast<double>(cellSize);
    const double radius = static_cast<double>(agentRadius);
    const double centerX = (static_cast<double>(x) + 0.5) * cell;
    const double centerZ = (static_cast<double>(z) + 0.5) * cell;
    const double mapMaxX = static_cast<double>(width) * cell;
    const double mapMaxZ = static_cast<double>(height) * cell;

    // Keep the entire circular agent inside the baked navigation area.
    if (centerX - radius < 0.0 || centerZ - radius < 0.0 ||
        centerX + radius > mapMaxX || centerZ + radius > mapMaxZ)
    {
        return false;
    }

    const double radiusSquared = radius * radius;
    const double rawRange = std::ceil(radius / cell) + 1.0;
    const int maxGridDimension = std::max(width, height);
    const int searchRange = rawRange >= static_cast<double>(maxGridDimension)
                                ? maxGridDimension
                                : static_cast<int>(rawRange);

    // Use 64-bit bounds so z +/- searchRange cannot overflow signed int.
    const int64_t minZ = std::max<int64_t>(0, static_cast<int64_t>(z) - searchRange);
    const int64_t maxZ = std::min<int64_t>(height - 1, static_cast<int64_t>(z) + searchRange);
    const int64_t minX = std::max<int64_t>(0, static_cast<int64_t>(x) - searchRange);
    const int64_t maxX = std::min<int64_t>(width - 1, static_cast<int64_t>(x) + searchRange);

    // Obstacles occupy whole grid cells. Test the distance from the agent
    // centre to each blocked cell rectangle, rather than using a square mask.
    for (int64_t obstacleZ = minZ; obstacleZ <= maxZ; ++obstacleZ)
    {
        for (int64_t obstacleX = minX; obstacleX <= maxX; ++obstacleX)
        {
            const size_t obstacleIndex = static_cast<size_t>(obstacleZ) * static_cast<size_t>(width) +
                                          static_cast<size_t>(obstacleX);
            if (obstacleIndex >= nodes.size())
                return false;
            if (nodes[obstacleIndex].IsWalkable(ignoredGameObjects))
                continue;

            const double obstacleMinX = static_cast<double>(obstacleX) * cell;
            const double obstacleMaxX = obstacleMinX + cell;
            const double obstacleMinZ = static_cast<double>(obstacleZ) * cell;
            const double obstacleMaxZ = obstacleMinZ + cell;

            const double closestX = std::clamp(centerX, obstacleMinX, obstacleMaxX);
            const double closestZ = std::clamp(centerZ, obstacleMinZ, obstacleMaxZ);
            const double deltaX = centerX - closestX;
            const double deltaZ = centerZ - closestZ;

            if (deltaX * deltaX + deltaZ * deltaZ <= radiusSquared)
                return false;
        }
    }

    return true;
}
}  // namespace

GridNavigation::GridNavigation(const vec3& gridOrigin, int w, int h, float size)
    : width(w)
    , height(h)
    , cellSize(size)
    , origin(gridOrigin)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("GridNavigation: width and height must be positive.");
    if (!std::isfinite(cellSize) || cellSize <= 0.0f)
        throw std::invalid_argument("GridNavigation: cellSize must be finite and greater than zero.");
    if (!IsFiniteVec3(origin))
        throw std::invalid_argument("GridNavigation: origin must contain finite coordinates.");

    const size_t gridWidth = static_cast<size_t>(width);
    const size_t gridHeight = static_cast<size_t>(height);
    if (gridWidth > std::numeric_limits<size_t>::max() / gridHeight)
        throw std::length_error("GridNavigation: width * height overflows size_t.");

    const size_t nodeCount = gridWidth * gridHeight;
    // The implementation exposes and internally uses int node indices.
    if (nodeCount > static_cast<size_t>(std::numeric_limits<int>::max()))
        throw std::length_error("GridNavigation: grid is too large for int node indices.");
    if (nodeCount > nodes.max_size())
        throw std::length_error("GridNavigation: requested grid exceeds vector::max_size().");

    LOG_DEBUG << "Creating navigation grid: " << width << "x" << height
              << ", nodes=" << nodeCount << ", cellSize=" << cellSize
              << ", origin=" << origin.x << "," << origin.y << "," << origin.z;

    nodes.resize(nodeCount);
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width; ++x)
        {
            const size_t index = static_cast<size_t>(y) * gridWidth + static_cast<size_t>(x);
            nodes[index].x = x;
            nodes[index].y = y;
            nodes[index].obstacles.clear();
        }
    }

    auto initialWorkspace = std::make_unique<SearchWorkspace>();
    initialWorkspace->searchState.resize(nodeCount);
    searchWorkspaces.push_back(std::move(initialWorkspace));

    LOG_DEBUG << "--- GRID DEBUG (Size: " << width << "x" << height
              << ", Cell: " << cellSize << ", Origin: " << origin.x << "," << origin.z << ") ---";
}

std::vector<vec3> GridNavigation::CalculatePath(float agentRadius, const vec3& startPos, const vec3& targetPos,
                                                const std::vector<IdType>& excludeGameObjectIds)
{
    if (!std::isfinite(agentRadius) || agentRadius < 0.0f)
    {
        LOG_WARN << "CalculatePath: Invalid agent radius " << agentRadius << ". Using 0.0.";
        agentRadius = 0.0f;
    }

    const auto path = CalculatePathImpl(agentRadius, startPos, targetPos, excludeGameObjectIds);
    return SmoothPath(path, agentRadius, excludeGameObjectIds);
}

std::vector<vec3> GridNavigation::CalculateFarthestPath(float agentRadius, const vec3& startPos,
                                                        const std::vector<IdType>& excludeGameObjectIds)
{
    if (!std::isfinite(agentRadius) || agentRadius < 0.0f)
    {
        LOG_WARN << "CalculateFarthestPath: Invalid agent radius " << agentRadius << ". Using 0.0.";
        agentRadius = 0.0f;
    }

    const int startIdx = GetIndexFromWorldPos(startPos);
    if (startIdx == -1)
    {
        LOG_WARN << "CalculateFarthestPath: Start position is outside the navigation grid: " << startPos;
        return {};
    }

    std::shared_lock lk(nodesMutex);

    // The start cell may be occupied (for example, the NPC is overlapping an
    // enemy). We still allow the search to leave it; all destination cells
    // must satisfy the full agent-radius clearance check.
    if (!IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius,
                                nodes[startIdx].x, nodes[startIdx].y, excludeGameObjectIds))
    {
        LOG_DEBUG << "CalculateFarthestPath: Start cell has insufficient clearance; searching for an escape route from "
                  << startPos;
    }

    constexpr std::array<std::pair<int, int>, 8> directions = {
        {{-1, 0}, {1, 0}, {0, -1}, {0, 1}, {-1, -1}, {-1, 1}, {1, -1}, {1, 1}}};
    constexpr uint32_t diagonalCost = 141;
    constexpr uint32_t straightCost = 100;
    constexpr uint32_t infinity = std::numeric_limits<uint32_t>::max();

    std::vector<uint32_t> costs(nodes.size(), infinity);
    std::vector<int> parents(nodes.size(), -1);
    using QueueNode = std::pair<uint32_t, int>;
    std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> open;

    costs[static_cast<size_t>(startIdx)] = 0;
    open.push({0, startIdx});

    int farthestIdx = startIdx;
    uint32_t farthestCost = 0;

    while (!open.empty())
    {
        const auto [currentCost, currentIdx] = open.top();
        open.pop();

        if (currentCost != costs[static_cast<size_t>(currentIdx)])
            continue;

        if (currentCost > farthestCost)
        {
            farthestCost = currentCost;
            farthestIdx = currentIdx;
        }

        const int x = nodes[static_cast<size_t>(currentIdx)].x;
        const int z = nodes[static_cast<size_t>(currentIdx)].y;

        for (const auto& [dx, dz] : directions)
        {
            const int nx = x + dx;
            const int nz = z + dz;
            if (nx < 0 || nx >= width || nz < 0 || nz >= height)
                continue;

            const int nextIdx = nz * width + nx;
            if (!IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius,
                                        nx, nz, excludeGameObjectIds))
            {
                continue;
            }

            const bool diagonal = dx != 0 && dz != 0;
            if (diagonal &&
                (!IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius, nx, z, excludeGameObjectIds) ||
                 !IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius, x, nz, excludeGameObjectIds)))
            {
                continue;
            }

            const uint32_t stepCost = diagonal ? diagonalCost : straightCost;
            if (currentCost > infinity - stepCost)
                continue;
            const uint32_t newCost = currentCost + stepCost;

            if (newCost < costs[static_cast<size_t>(nextIdx)])
            {
                costs[static_cast<size_t>(nextIdx)] = newCost;
                parents[static_cast<size_t>(nextIdx)] = currentIdx;
                open.push({newCost, nextIdx});
            }
        }
    }

    const auto reachableNodes = std::count_if(costs.begin(), costs.end(),
                                              [](uint32_t cost) { return cost != infinity; });
    LOG_DEBUG << "CalculateFarthestPath: Reachable nodes: " << reachableNodes;

    if (farthestIdx == startIdx)
    {
        LOG_WARN << "CalculateFarthestPath: No reachable node beyond start position. NPC cannot escape from: " << startPos;
        return {};
    }

    std::vector<vec3> path;
    int currentIdx = farthestIdx;
    size_t reconstructionSteps = 0;
    while (currentIdx != startIdx)
    {
        if (currentIdx < 0 || static_cast<size_t>(currentIdx) >= nodes.size() ||
            ++reconstructionSteps > nodes.size())
        {
            LOG_ERROR << "CalculateFarthestPath: Invalid parent chain while reconstructing path.";
            return {};
        }

        const auto& node = nodes[static_cast<size_t>(currentIdx)];
        path.emplace_back(origin.x + node.x * cellSize + cellSize * 0.5f,
                          node.height,
                          origin.z + node.y * cellSize + cellSize * 0.5f);
        currentIdx = parents[static_cast<size_t>(currentIdx)];
    }

    std::reverse(path.begin(), path.end());
    if (path.empty())
        return {};

    LOG_DEBUG << "CalculateFarthestPath: Farthest index: " << farthestIdx;
    LOG_DEBUG << "CalculateFarthestPath: Farthest cost: " << farthestCost;
    LOG_DEBUG << "CalculateFarthestPath: Raw path size: " << path.size();
    LOG_DEBUG << "CalculateFarthestPath: Raw path end: " << path.back();

    // SmoothPath acquires nodesMutex itself.
    lk.unlock();
    auto smoothedPath = SmoothPath(path, agentRadius, excludeGameObjectIds);
    LOG_DEBUG << "CalculateFarthestPath: Smoothed path size: " << smoothedPath.size();
    return smoothedPath;
}

std::vector<vec3> GridNavigation::CalculatePathImpl(float agentRadius, const vec3& startPos, const vec3& targetPos,
                                                    const std::vector<IdType>& excludeGameObjectIds)
{
    const int startIdx = GetIndexFromWorldPos(startPos);
    int targetIdx = GetIndexFromWorldPos(targetPos);

    if (startIdx == -1 || targetIdx == -1)
    {
        LOG_WARN << "Get index failure for startPos: " << startPos.x << "," << startPos.z
                 << " or targetPos: " << targetPos.x << "," << targetPos.z;
        return {};
    }

    std::shared_lock lk(nodesMutex);

    if (!IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius,
                                nodes[static_cast<size_t>(targetIdx)].x,
                                nodes[static_cast<size_t>(targetIdx)].y, excludeGameObjectIds))
    {
        const int fallbackIdx = FindNearestWalkableIndex(targetIdx, startIdx, agentRadius, excludeGameObjectIds);
        if (fallbackIdx == -1)
        {
            LOG_DEBUG << "Target and nearby area are unwalkable";
            return {};
        }
        targetIdx = fallbackIdx;
    }

    struct ScopedWorkspace
    {
        std::mutex& poolMutex;
        std::vector<std::unique_ptr<SearchWorkspace>>& pool;
        std::unique_ptr<SearchWorkspace> workspace;

        ScopedWorkspace(std::mutex& mutex, std::vector<std::unique_ptr<SearchWorkspace>>& workspaces,
                        size_t nodeCount)
            : poolMutex(mutex)
            , pool(workspaces)
        {
            {
                std::lock_guard poolLock(poolMutex);
                if (!pool.empty())
                {
                    workspace = std::move(pool.back());
                    pool.pop_back();
                }
            }
            if (!workspace)
                workspace = std::make_unique<SearchWorkspace>();
            if (workspace->searchState.size() != nodeCount)
                workspace->searchState.resize(nodeCount);
        }

        ~ScopedWorkspace() noexcept
        {
            // Returning a workspace to the cache must not throw from a
            // destructor (which would otherwise call std::terminate).
            try
            {
                std::lock_guard poolLock(poolMutex);
                pool.push_back(std::move(workspace));
            }
            catch (...)
            {
                // The workspace is safely discarded if the cache cannot grow.
            }
        }
    };

    ScopedWorkspace workspaceGuard(searchPoolMutex, searchWorkspaces, nodes.size());
    auto& workspace = *workspaceGuard.workspace;
    auto& searchState = workspace.searchState;
    auto& openHeapBuffer = workspace.openHeapBuffer;
    auto& searchGeneration = workspace.searchGeneration;

    if (searchGeneration == std::numeric_limits<uint32_t>::max())
    {
        for (auto& state : searchState)
        {
            state.seenGeneration = 0;
            state.closedGeneration = 0;
        }
        searchGeneration = 1;
    }
    else
    {
        ++searchGeneration;
    }
    const uint32_t generation = searchGeneration;

    const int targetX = nodes[static_cast<size_t>(targetIdx)].x;
    const int targetY = nodes[static_cast<size_t>(targetIdx)].y;

    LOG_DEBUG << "DEBUG: StartIdx: " << startIdx << " TargetIdx: " << targetIdx;

    auto& startState = searchState[static_cast<size_t>(startIdx)];
    startState.gCost = 0;
    startState.hCost = GetDistance(nodes[static_cast<size_t>(startIdx)].x,
                                   nodes[static_cast<size_t>(startIdx)].y, targetX, targetY);
    startState.parent = -1;
    startState.seenGeneration = generation;

    openHeapBuffer.clear();
    openHeapBuffer.push_back({startState.hCost, startState.hCost, startIdx});
    std::push_heap(openHeapBuffer.begin(), openHeapBuffer.end(), std::greater<OpenNode>{});

    int bestPartialIdx = startIdx;
    uint32_t minHCost = startState.hCost;

    constexpr std::array<std::pair<int, int>, 8> directions = {{
        {-1, 0}, {1, 0}, {0, -1}, {0, 1},
        {-1, -1}, {-1, 1}, {1, -1}, {1, 1},
    }};
    constexpr uint32_t diagonalCost = 141;
    constexpr uint32_t straightCost = 100;
    constexpr uint32_t infinity = std::numeric_limits<uint32_t>::max();

    while (!openHeapBuffer.empty())
    {
        std::pop_heap(openHeapBuffer.begin(), openHeapBuffer.end(), std::greater<OpenNode>{});
        const int currentIdx = openHeapBuffer.back().index;
        openHeapBuffer.pop_back();

        auto& currentState = searchState[static_cast<size_t>(currentIdx)];
        if (currentState.closedGeneration == generation)
            continue;

        if (currentIdx == targetIdx)
        {
            LOG_DEBUG << "RetracePath";
            return RetracePath(startIdx, targetIdx, searchState);
        }

        currentState.closedGeneration = generation;
        if (currentState.hCost < minHCost)
        {
            minHCost = currentState.hCost;
            bestPartialIdx = currentIdx;
        }

        const int currentX = nodes[static_cast<size_t>(currentIdx)].x;
        const int currentY = nodes[static_cast<size_t>(currentIdx)].y;
        const uint32_t currentG = currentState.gCost;

        for (const auto& [dx, dy] : directions)
        {
            const int checkX = currentX + dx;
            const int checkY = currentY + dy;
            if (checkX < 0 || checkX >= width || checkY < 0 || checkY >= height)
                continue;

            const int neighborIdx = checkY * width + checkX;
            auto& neighborState = searchState[static_cast<size_t>(neighborIdx)];
            if (neighborState.closedGeneration == generation)
                continue;

            if (!IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius,
                                        checkX, checkY, excludeGameObjectIds))
            {
                continue;
            }

            const bool diagonal = dx != 0 && dy != 0;
            if (diagonal &&
                (!IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius,
                                         checkX, currentY, excludeGameObjectIds) ||
                 !IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius,
                                         currentX, checkY, excludeGameObjectIds)))
            {
                continue;
            }

            const uint32_t stepCost = diagonal ? diagonalCost : straightCost;
            if (currentG > infinity - stepCost)
                continue;
            const uint32_t newG = currentG + stepCost;

            if (neighborState.seenGeneration != generation || newG < neighborState.gCost)
            {
                if (neighborState.seenGeneration != generation)
                {
                    neighborState.hCost = GetDistance(checkX, checkY, targetX, targetY);
                    neighborState.seenGeneration = generation;
                }
                neighborState.gCost = newG;
                neighborState.parent = currentIdx;

                const uint32_t fCost = newG > infinity - neighborState.hCost
                                           ? infinity
                                           : newG + neighborState.hCost;
                openHeapBuffer.push_back({fCost, neighborState.hCost, neighborIdx});
                std::push_heap(openHeapBuffer.begin(), openHeapBuffer.end(), std::greater<OpenNode>{});
            }
        }
    }

    if (bestPartialIdx != startIdx)
    {
        LOG_DEBUG << "Full path not found, return partial";
        return RetracePath(startIdx, bestPartialIdx, searchState);
    }

    LOG_DEBUG << "return empty";
    return {};
}

bool GridNavigation::IsWalkable(const vec3& position, const IgnoredGameObjects& ignoredGameObjects) const
{
    const int index = GetIndexFromWorldPos(position);
    if (index < 0 || static_cast<size_t>(index) >= nodes.size())
        return false;

    std::shared_lock lk(nodesMutex);
    return nodes[static_cast<size_t>(index)].IsWalkable(ignoredGameObjects);
}

void GridNavigation::InObstacleCountInNode(IdType gameObjectId, int x, int y)
{
    std::unique_lock lk(nodesMutex);
    AddObstacleToNodeUnlocked(gameObjectId, x, y);
}

std::vector<NavNode> GridNavigation::GetNodes() const
{
    std::shared_lock lk(nodesMutex);
    return nodes;
}

void GridNavigation::ReadNodes(const std::function<void(const std::vector<NavNode>&)>& reader) const
{
    if (!reader)
        return;
    std::shared_lock lk(nodesMutex);
    reader(nodes);
}

vec2ui GridNavigation::WorldToGrid(const vec3& pos) const
{
    const unsigned int invalid = std::numeric_limits<unsigned int>::max();
    if (width <= 0 || height <= 0 || !std::isfinite(cellSize) || cellSize <= 0.0f || !IsFiniteVec3(pos))
        return {invalid, invalid};

    const double localX = (static_cast<double>(pos.x) - static_cast<double>(origin.x)) /
                          static_cast<double>(cellSize);
    const double localZ = (static_cast<double>(pos.z) - static_cast<double>(origin.z)) /
                          static_cast<double>(cellSize);
    const double gridX = std::floor(localX);
    const double gridZ = std::floor(localZ);
    if (gridX < 0.0 || gridX >= width || gridZ < 0.0 || gridZ >= height)
        return {invalid, invalid};

    return {static_cast<unsigned int>(gridX), static_cast<unsigned int>(gridZ)};
}

int GridNavigation::GetIndexFromWorldPos(const vec3& worldPos) const
{
    if (width <= 0 || height <= 0 || !std::isfinite(cellSize) || cellSize <= 0.0f || !IsFiniteVec3(worldPos))
        return -1;

    const double localX = (static_cast<double>(worldPos.x) - static_cast<double>(origin.x)) /
                          static_cast<double>(cellSize);
    const double localZ = (static_cast<double>(worldPos.z) - static_cast<double>(origin.z)) /
                          static_cast<double>(cellSize);
    if (!std::isfinite(localX) || !std::isfinite(localZ))
        return -1;

    const double gridX = std::floor(localX);
    const double gridZ = std::floor(localZ);
    if (gridX < 0.0 || gridX >= static_cast<double>(width) ||
        gridZ < 0.0 || gridZ >= static_cast<double>(height))
    {
        return -1;
    }

    const int x = static_cast<int>(gridX);
    const int z = static_cast<int>(gridZ);
    return z * width + x;
}

int GridNavigation::FindNearestWalkableIndex(int targetIdx, int startIdx, float agentRadius,
                                             const IgnoredGameObjects& excludeGameObjectIds) const
{
    if (targetIdx < 0 || startIdx < 0 ||
        static_cast<size_t>(targetIdx) >= nodes.size() || static_cast<size_t>(startIdx) >= nodes.size())
    {
        return -1;
    }

    const int targetX = nodes[static_cast<size_t>(targetIdx)].x;
    const int targetY = nodes[static_cast<size_t>(targetIdx)].y;
    const int startX = nodes[static_cast<size_t>(startIdx)].x;
    const int startY = nodes[static_cast<size_t>(startIdx)].y;

    int bestIdx = -1;
    uint32_t bestTargetDistance = std::numeric_limits<uint32_t>::max();
    uint32_t bestStartDistance = std::numeric_limits<uint32_t>::max();

    auto considerCell = [&](int x, int y)
    {
        if (x < 0 || x >= width || y < 0 || y >= height)
            return;
        const int index = y * width + x;
        if (!IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius,
                                    x, y, excludeGameObjectIds))
        {
            return;
        }

        const uint32_t targetDistance = GetDistance(x, y, targetX, targetY);
        const uint32_t startDistance = GetDistance(x, y, startX, startY);
        if (targetDistance < bestTargetDistance ||
            (targetDistance == bestTargetDistance && startDistance < bestStartDistance))
        {
            bestTargetDistance = targetDistance;
            bestStartDistance = startDistance;
            bestIdx = index;
        }
    };

    constexpr int maxSearchRadius = 64;
    const int maxRadius = std::min(maxSearchRadius, std::max(width, height));
    for (int radius = 1; radius <= maxRadius; ++radius)
    {
        if (bestIdx != -1 && static_cast<uint32_t>(radius) * 100u > bestTargetDistance)
            break;

        for (int dx = -radius; dx <= radius; ++dx)
        {
            considerCell(targetX + dx, targetY - radius);
            considerCell(targetX + dx, targetY + radius);
        }
        for (int dy = -radius + 1; dy <= radius - 1; ++dy)
        {
            considerCell(targetX - radius, targetY + dy);
            considerCell(targetX + radius, targetY + dy);
        }
    }

    return bestIdx;
}

std::vector<vec3> GridNavigation::RetracePath(int startIdx, int endIdx,
                                              const std::vector<SearchNodeState>& searchState) const
{
    std::vector<vec3> path;
    if (startIdx < 0 || endIdx < 0 ||
        static_cast<size_t>(startIdx) >= nodes.size() || static_cast<size_t>(endIdx) >= nodes.size() ||
        searchState.size() != nodes.size())
    {
        LOG_ERROR << "RetracePath: Invalid start/end/search-state index.";
        return {};
    }

    int currentIdx = endIdx;
    size_t steps = 0;
    while (currentIdx != startIdx)
    {
        if (currentIdx < 0 || static_cast<size_t>(currentIdx) >= nodes.size() ||
            ++steps > searchState.size())
        {
            LOG_ERROR << "RetracePath: Invalid or cyclic parent chain.";
            return {};
        }

        const auto& node = nodes[static_cast<size_t>(currentIdx)];
        path.emplace_back(origin.x + node.x * cellSize + cellSize * 0.5f,
                          node.height,
                          origin.z + node.y * cellSize + cellSize * 0.5f);
        currentIdx = searchState[static_cast<size_t>(currentIdx)].parent;
    }

    std::reverse(path.begin(), path.end());
    return path;
}

uint32_t GridNavigation::GetDistance(int ax, int ay, int bx, int by) const
{
    const uint64_t distanceX = static_cast<uint64_t>(std::abs(static_cast<int64_t>(ax) - bx));
    const uint64_t distanceY = static_cast<uint64_t>(std::abs(static_cast<int64_t>(ay) - by));
    const uint64_t diagonal = std::min(distanceX, distanceY);
    const uint64_t straight = std::max(distanceX, distanceY) - diagonal;
    const uint64_t result = 141ull * diagonal + 100ull * straight;
    return result > std::numeric_limits<uint32_t>::max()
               ? std::numeric_limits<uint32_t>::max()
               : static_cast<uint32_t>(result);
}

void GridNavigation::AddObstacleToNodeUnlocked(IdType gameObjectId, int x, int y)
{
    if (x >= 0 && x < width && y >= 0 && y < height)
        AddObstacleToNodeIndexUnlocked(gameObjectId, y * width + x);
}

void GridNavigation::AddObstacleToNodeIndexUnlocked(IdType gameObjectId, int idx)
{
    if (idx >= 0 && static_cast<size_t>(idx) < nodes.size())
    {
        if (nodes[static_cast<size_t>(idx)].obstacles.insert(gameObjectId).second)
            affectedIdxByObjects[gameObjectId].push_back(idx);
    }
}

void GridNavigation::AddObstacle(IdType gameObjectId, const BoundingBox& box)
{
    GridRange checkedRange;
    if (!TryGetGridRange(box.min().x, box.max().x, box.min().z, box.max().z,
                         width, height, cellSize, origin, checkedRange))
    {
        return;
    }

    std::unique_lock lk(nodesMutex);
    for (int x = checkedRange.startX; x <= checkedRange.endX; ++x)
    {
        for (int z = checkedRange.startZ; z <= checkedRange.endZ; ++z)
            AddObstacleToNodeUnlocked(gameObjectId, x, z);
    }
}

void GridNavigation::BakeTerrain(IdType gameObjectId, const TerrainHeightGetter& heightGetter, float maxClimbAngle)
{
    if (!std::isfinite(maxClimbAngle))
    {
        LOG_WARN << "BakeTerrain: maxClimbAngle is not finite.";
        return;
    }

    const float maxSlope = std::tan(glm::radians(maxClimbAngle)) * cellSize;
    if (!std::isfinite(maxSlope) || maxSlope < 0.0f)
    {
        LOG_WARN << "BakeTerrain: calculated max slope is invalid.";
        return;
    }

    const size_t nodeCount = nodes.size();
    std::vector<std::optional<float>> sampledHeights(nodeCount);
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width; ++x)
        {
            const size_t index = static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x);
            const vec3 worldPos = GetWorldPosFromIndex(x, y);
            sampledHeights[index] = heightGetter.GetHeightofTerrain(worldPos.x, worldPos.z);
        }
    }

    std::unique_lock lk(nodesMutex);
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width; ++x)
        {
            const int index = y * width + x;
            const auto& sampledHeight = sampledHeights[static_cast<size_t>(index)];
            if (sampledHeight.has_value() && std::isfinite(*sampledHeight))
            {
                nodes[static_cast<size_t>(index)].height = *sampledHeight;
                nodes[static_cast<size_t>(index)].obstacles.erase(gameObjectId);
            }
            else
            {
                // Do not replace obstacles belonging to other objects.
                AddObstacleToNodeIndexUnlocked(gameObjectId, index);
                continue;
            }

            if (x > 0)
            {
                const float previousHeight = nodes[static_cast<size_t>(index - 1)].height;
                if (std::abs(nodes[static_cast<size_t>(index)].height - previousHeight) > maxSlope)
                {
                    AddObstacleToNodeIndexUnlocked(gameObjectId, index);
                    AddObstacleToNodeIndexUnlocked(gameObjectId, index - 1);
                }
            }

            if (y > 0)
            {
                const float previousHeight = nodes[static_cast<size_t>(index - width)].height;
                if (std::abs(nodes[static_cast<size_t>(index)].height - previousHeight) > maxSlope)
                {
                    AddObstacleToNodeIndexUnlocked(gameObjectId, index);
                    AddObstacleToNodeIndexUnlocked(gameObjectId, index - width);
                }
            }
        }
    }
}

vec3 GridNavigation::GetWorldPosFromIndex(int x, int y, float worldHeight) const
{
    return vec3(origin.x + x * cellSize + cellSize * 0.5f,
                worldHeight,
                origin.z + y * cellSize + cellSize * 0.5f);
}

std::vector<vec3> GridNavigation::SmoothPath(const std::vector<vec3>& path, float agentRadius,
                                            const IgnoredGameObjects& ignoredGameObjects) const
{
    if (path.size() < 3)
        return path;

    if (!std::isfinite(agentRadius) || agentRadius < 0.0f)
    {
        LOG_WARN << "SmoothPath: Invalid agent radius " << agentRadius << ". Using 0.0.";
        agentRadius = 0.0f;
    }

    LOG_DEBUG << "SmoothPath: Input path size " << path.size() << ", agent radius " << agentRadius;
    std::shared_lock lk(nodesMutex);

    std::vector<vec3> smoothedPath;
    smoothedPath.reserve(path.size());
    smoothedPath.push_back(path.front());

    size_t currentIndex = 0;
    while (currentIndex < path.size() - 1)
    {
        size_t nextVisibleIndex = currentIndex + 1;
        // Search backwards: the first visible point is the furthest visible
        // point. Visibility is not assumed to be monotonic along the path.
        for (size_t i = path.size() - 1; i > currentIndex + 1; --i)
        {
            if (HasLineOfSightUnlocked(path[currentIndex], path[i], agentRadius, ignoredGameObjects))
            {
                nextVisibleIndex = i;
                break;
            }
        }

        smoothedPath.push_back(path[nextVisibleIndex]);
        currentIndex = nextVisibleIndex;
    }

    LOG_DEBUG << "Output path size " << smoothedPath.size();
    return smoothedPath;
}

bool GridNavigation::HasLineOfSight(const vec3& start, const vec3& end,
                                   const IgnoredGameObjects& ignoredGameObjects) const
{
    std::shared_lock lk(nodesMutex);
    return HasLineOfSightUnlocked(start, end, 0.0f, ignoredGameObjects);
}

bool GridNavigation::HasLineOfSightUnlocked(const vec3& start, const vec3& end, float agentRadius,
                                            const IgnoredGameObjects& ignoredGameObjects) const
{
    if (width <= 0 || height <= 0 || !std::isfinite(cellSize) || cellSize <= 0.0f ||
        !IsFiniteVec3(start) || !IsFiniteVec3(end) ||
        !std::isfinite(agentRadius) || agentRadius < 0.0f)
    {
        return false;
    }

    const double cell = static_cast<double>(cellSize);
    const double startGridX = (static_cast<double>(start.x) - origin.x) / cell;
    const double startGridZ = (static_cast<double>(start.z) - origin.z) / cell;
    const double endGridX = (static_cast<double>(end.x) - origin.x) / cell;
    const double endGridZ = (static_cast<double>(end.z) - origin.z) / cell;

    if (!std::isfinite(startGridX) || !std::isfinite(startGridZ) ||
        !std::isfinite(endGridX) || !std::isfinite(endGridZ))
    {
        return false;
    }

    // The upper/right edge is outside the grid, matching GetIndexFromWorldPos.
    if (startGridX < 0.0 || startGridX >= width || startGridZ < 0.0 || startGridZ >= height ||
        endGridX < 0.0 || endGridX >= width || endGridZ < 0.0 || endGridZ >= height)
    {
        return false;
    }

    int x = static_cast<int>(std::floor(startGridX));
    int z = static_cast<int>(std::floor(startGridZ));
    const int endX = static_cast<int>(std::floor(endGridX));
    const int endZ = static_cast<int>(std::floor(endGridZ));

    const double dx = endGridX - startGridX;
    const double dz = endGridZ - startGridZ;
    const int stepX = dx > 0.0 ? 1 : (dx < 0.0 ? -1 : 0);
    const int stepZ = dz > 0.0 ? 1 : (dz < 0.0 ? -1 : 0);
    const double infinity = std::numeric_limits<double>::infinity();
    const double deltaX = stepX != 0 ? 1.0 / std::abs(dx) : infinity;
    const double deltaZ = stepZ != 0 ? 1.0 / std::abs(dz) : infinity;
    const double nextBoundaryX = stepX > 0 ? static_cast<double>(x + 1) : static_cast<double>(x);
    const double nextBoundaryZ = stepZ > 0 ? static_cast<double>(z + 1) : static_cast<double>(z);

    double maxX = stepX != 0 ? (nextBoundaryX - startGridX) / dx : infinity;
    double maxZ = stepZ != 0 ? (nextBoundaryZ - startGridZ) / dz : infinity;
    maxX = std::max(0.0, maxX);
    maxZ = std::max(0.0, maxZ);

    // Be conservative while smoothing: the traversed cells need clearance
    // for the radius and for the cell-centre approximation.
    const float lineClearanceRadius = agentRadius > 0.0f
                                          ? agentRadius + cellSize * 0.70710678118f
                                          : 0.0f;
    auto isCellWalkable = [&](int cellX, int cellZ)
    {
        return IsCellWalkableForAgent(nodes, width, height, cellSize,
                                      lineClearanceRadius, cellX, cellZ, ignoredGameObjects);
    };

    constexpr double boundaryEpsilon = 1e-8;
    const bool verticalBoundaryLine = stepX == 0 &&
                                      std::abs(startGridX - std::round(startGridX)) <= boundaryEpsilon;
    const bool horizontalBoundaryLine = stepZ == 0 &&
                                        std::abs(startGridZ - std::round(startGridZ)) <= boundaryEpsilon;

    auto checkCell = [&](int cellX, int cellZ)
    {
        if (!isCellWalkable(cellX, cellZ))
            return false;
        if (verticalBoundaryLine && !isCellWalkable(cellX - 1, cellZ))
            return false;
        if (horizontalBoundaryLine && !isCellWalkable(cellX, cellZ - 1))
            return false;
        if (verticalBoundaryLine && horizontalBoundaryLine && !isCellWalkable(cellX - 1, cellZ - 1))
            return false;
        return true;
    };

    if (!checkCell(x, z))
        return false;
    if (x == endX && z == endZ)
        return true;

    const size_t maxIterations = static_cast<size_t>(width) + static_cast<size_t>(height) + 2u;
    size_t iterations = 0;
    while (x != endX || z != endZ)
    {
        if (++iterations > maxIterations)
            return false;

        const bool crossesCorner = std::isfinite(maxX) && std::isfinite(maxZ) &&
                                   std::abs(maxX - maxZ) <=
                                       1e-10 * std::max(1.0, std::max(std::abs(maxX), std::abs(maxZ)));
        if (crossesCorner)
        {
            if (stepX != 0 && !isCellWalkable(x + stepX, z))
                return false;
            if (stepZ != 0 && !isCellWalkable(x, z + stepZ))
                return false;

            x += stepX;
            z += stepZ;
            maxX += deltaX;
            maxZ += deltaZ;
            if (!checkCell(x, z))
                return false;
        }
        else if (maxX < maxZ)
        {
            x += stepX;
            maxX += deltaX;
            if (!checkCell(x, z))
                return false;
        }
        else
        {
            z += stepZ;
            maxZ += deltaZ;
            if (!checkCell(x, z))
                return false;
        }
    }

    return true;
}

void GridNavigation::AddObstacle(IdType gameObjectId, Model& model, const glm::mat4& modelTransform,
                                 float agentRadius)
{
    if (!std::isfinite(agentRadius) || agentRadius < 0.0f)
    {
        LOG_WARN << "AddObstacle(Model): Invalid agent radius " << agentRadius << ".";
        return;
    }

    const auto worldAABB = model.transformBoundingBox(modelTransform).expanded(agentRadius);
    GridRange range;
    if (!TryGetGridRange(worldAABB.min().x, worldAABB.max().x,
                         worldAABB.min().z, worldAABB.max().z,
                         width, height, cellSize, origin, range))
    {
        return;
    }

    struct MeshCollisionData
    {
        mat4 invTransform;
        BoundingBox localBox;
    };
    std::vector<MeshCollisionData> meshData;
    for (const auto& mesh : model.GetMeshes())
    {
        const auto fullMeshTransform = modelTransform * mesh.GetMeshTransform();
        meshData.push_back({glm::inverse(fullMeshTransform), mesh.getBoundingBox().expanded(agentRadius)});
    }

    std::vector<int> hitIndices;
    for (int x = range.startX; x <= range.endX; ++x)
    {
        for (int z = range.startZ; z <= range.endZ; ++z)
        {
            const auto cellWorldPos = GetWorldPosFromIndex(x, z);
            const float halfCell = cellSize * 0.5f;
            const BoundingBox cellAABB(cellWorldPos - vec3(halfCell), cellWorldPos + vec3(halfCell));

            bool hit = false;
            for (const auto& data : meshData)
            {
                const auto localCellBox = cellAABB.transformed(data.invTransform);
                if (data.localBox.intersects(localCellBox))
                {
                    hit = true;
                    break;
                }
            }

            if (hit)
                hitIndices.push_back(z * width + x);
        }
    }

    if (hitIndices.empty())
        return;

    std::unique_lock lk(nodesMutex);
    for (int index : hitIndices)
        AddObstacleToNodeIndexUnlocked(gameObjectId, index);
}

void GridNavigation::AddObstacle(IdType gameObjectId, Physics::IPhysicsApi& api,
                                 IdType currentRigidBodyId, const BoundingBox& worldBB, float agentHeight)
{
    (void)agentHeight;  // Kept in the public interface for the physics-provider contract.

    GridRange range;
    if (!TryGetGridRange(worldBB.min().x, worldBB.max().x,
                         worldBB.min().z, worldBB.max().z,
                         width, height, cellSize, origin, range))
    {
        return;
    }

    struct CellQuery
    {
        int x;
        int z;
        int idx;
        float height;
    };

    std::vector<CellQuery> queries;
    const size_t queryWidth = static_cast<size_t>(range.endX - range.startX + 1);
    const size_t queryHeight = static_cast<size_t>(range.endZ - range.startZ + 1);
    queries.reserve(queryWidth * queryHeight);

    {
        std::shared_lock lk(nodesMutex);
        for (int z = range.startZ; z <= range.endZ; ++z)
        {
            for (int x = range.startX; x <= range.endX; ++x)
            {
                const int index = z * width + x;
                queries.push_back({x, z, index, nodes[static_cast<size_t>(index)].height});
            }
        }
    }

    const vec3 halfExtents(cellSize * 0.5f, cellSize * 0.5f, cellSize * 0.5f);
    std::vector<int> hitIndices;
    for (const auto& query : queries)
    {
        const auto cellPosition = GetWorldPosFromIndex(query.x, query.z, query.height);
        const auto hitObjects = api.getObjectsInBox(cellPosition, halfExtents);
        if (std::find(hitObjects.begin(), hitObjects.end(), currentRigidBodyId) != hitObjects.end())
            hitIndices.push_back(query.idx);
    }

    if (hitIndices.empty())
        return;

    std::unique_lock lk(nodesMutex);
    for (int index : hitIndices)
        AddObstacleToNodeIndexUnlocked(gameObjectId, index);
}

bool GridNavigation::Raycast(const vec3& start, const vec3& end,
                             const IgnoredGameObjects& ignoredGameObjects)
{
    std::shared_lock lk(nodesMutex);
    return HasLineOfSightUnlocked(start, end, 0.0f, ignoredGameObjects);
}

int GridNavigation::GetWidth() const
{
    return width;
}

int GridNavigation::GetHeight() const
{
    return height;
}

float GridNavigation::GetCellSize() const
{
    return cellSize;
}

const vec3& GridNavigation::GetOrigin() const
{
    return origin;
}

void GridNavigation::RemoveObstacle(IdType gameObjectId)
{
    std::unique_lock lk(nodesMutex);
    const auto iterator = affectedIdxByObjects.find(gameObjectId);
    if (iterator != affectedIdxByObjects.end())
    {
        for (int index : iterator->second)
        {
            if (index >= 0 && static_cast<size_t>(index) < nodes.size())
                nodes[static_cast<size_t>(index)].obstacles.erase(gameObjectId);
        }
        affectedIdxByObjects.erase(iterator);
    }
    else
    {
        // Fallback also handles obstacle IDs created by legacy code paths.
        for (auto& node : nodes)
            node.obstacles.erase(gameObjectId);
    }
}

std::string GridNavigation::Dump(const std::vector<vec3>& path, std::optional<vec3> start,
                                 std::optional<vec3> end,
                                 const std::vector<std::pair<char, vec3>>& objects) const
{
    const auto currentNodes = GetNodes();
    const int gridHeight = GetHeight();
    const int gridWidth = GetWidth();
    const auto gridOrigin = GetOrigin();
    const float gridCellSize = GetCellSize();

    if (gridWidth <= 0 || gridHeight <= 0 || !std::isfinite(gridCellSize) || gridCellSize <= 0.0f)
        return "\n--- GRID VISUALIZATION ---\n<invalid grid>\n--------------------------";

    std::vector<std::string> display(static_cast<size_t>(gridHeight),
                                     std::string(static_cast<size_t>(gridWidth), '.'));
    for (int z = 0; z < gridHeight; ++z)
    {
        for (int x = 0; x < gridWidth; ++x)
        {
            const size_t index = static_cast<size_t>(z) * static_cast<size_t>(gridWidth) +
                                 static_cast<size_t>(x);
            if (index < currentNodes.size() && !currentNodes[index].IsWalkable())
                display[static_cast<size_t>(z)][static_cast<size_t>(x)] = '#';
        }
    }

    auto worldToLocalIndex = [&](const vec3& position) -> std::pair<int, int>
    {
        if (!IsFiniteVec3(position))
            return {-1, -1};
        const double xValue = std::floor((static_cast<double>(position.x) - gridOrigin.x) / gridCellSize);
        const double zValue = std::floor((static_cast<double>(position.z) - gridOrigin.z) / gridCellSize);
        if (xValue < 0.0 || xValue >= gridWidth || zValue < 0.0 || zValue >= gridHeight)
            return {-1, -1};
        return {static_cast<int>(xValue), static_cast<int>(zValue)};
    };

    auto markPosition = [&](const vec3& position, char symbol)
    {
        const auto [x, z] = worldToLocalIndex(position);
        if (x >= 0 && x < gridWidth && z >= 0 && z < gridHeight)
            display[static_cast<size_t>(z)][static_cast<size_t>(x)] = symbol;
    };

    auto markLine = [&](const vec3& from, const vec3& to)
    {
        auto [x0, z0] = worldToLocalIndex(from);
        auto [x1, z1] = worldToLocalIndex(to);
        if (x0 == -1 || z0 == -1 || x1 == -1 || z1 == -1)
            return;

        const int dx = std::abs(x1 - x0);
        const int dz = std::abs(z1 - z0);
        const int stepX = x0 < x1 ? 1 : -1;
        const int stepZ = z0 < z1 ? 1 : -1;
        int error = dx - dz;

        while (true)
        {
            if (x0 >= 0 && x0 < gridWidth && z0 >= 0 && z0 < gridHeight)
            {
                auto& cell = display[static_cast<size_t>(z0)][static_cast<size_t>(x0)];
                if (cell == '.')
                    cell = '*';
            }

            if (x0 == x1 && z0 == z1)
                break;

            const int twiceError = 2 * error;
            if (twiceError > -dz)
            {
                error -= dz;
                x0 += stepX;
            }
            if (twiceError < dx)
            {
                error += dx;
                z0 += stepZ;
            }
        }
    };

    for (size_t i = 1; i < path.size(); ++i)
        markLine(path[i - 1], path[i]);
    for (const auto& [symbol, position] : objects)
        markPosition(position, symbol);
    if (start)
        markPosition(*start, 'S');
    if (end)
        markPosition(*end, 'T');

    std::string output = "\n--- GRID VISUALIZATION ---\n. = Walkable, # = Blocked, * = Path, S = Start, T = Target\n";
    for (int z = gridHeight - 1; z >= 0; --z)
        output += display[static_cast<size_t>(z)] + "\n";
    output += "--------------------------";
    return output;
}

}  // namespace GameEngine
