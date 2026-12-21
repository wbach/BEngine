#pragma once

#include <Types.h>

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "EngineApi.h"

namespace GameEngine
{
namespace Physics
{
class IPhysicsApi;
}

class Model;
class BoundingBox;
class TerrainHeightGetter;

class ENGINE_API INavigationProvider
{
public:
    virtual ~INavigationProvider() = default;

    using IgnoredGameObjects = std::vector<IdType>;

    virtual std::vector<vec3> CalculatePath(float, const vec3&, const vec3&, const IgnoredGameObjects& = {})           = 0;
    virtual std::vector<vec3> CalculateFarthestPath(float, const vec3&, const IgnoredGameObjects& = {})                = 0;
    virtual void BakeTerrain(IdType, const TerrainHeightGetter&, float)                                                = 0;
    virtual void AddObstacle(IdType, const BoundingBox&)                                                               = 0;
    virtual void AddObstacle(IdType, Model&, const mat4&, float = 0.f)                                                 = 0;
    virtual void AddObstacle(IdType, Physics::IPhysicsApi&, IdType, const BoundingBox&, float = 0.f)                   = 0;
    virtual void RemoveObstacle(IdType)                                                                                = 0;
    virtual bool Raycast(const vec3&, const vec3&, const IgnoredGameObjects& = {})                                     = 0;
    virtual std::string Dump(const std::vector<vec3>& = {}, std::optional<vec3> = std::nullopt,
                             std::optional<vec3> = std::nullopt, const std::vector<std::pair<char, vec3>>& = {}) const = 0;
    virtual void CleanUp()                                                                                             = 0;
};

}  // namespace GameEngine
