#include <atomic>
#include <thread>
#include <vector>

#include "GameEngine/Components/Physics/CapsuleShape.h"
#include "GameEngine/Components/Physics/Rigidbody.h"
#include "GameEngine/Components/Renderer/Terrain/TerrainRendererComponent.h"
#include "GameEngine/Scene/Navigation/GridNavigation.h"
#include "Tests/UT/EngineBasedTest.h"

using namespace GameEngine;
using namespace GameEngine::Components;
using namespace ::testing;

struct NavigationManagerTests : public EngineBasedTest
{
    void SetUp() override
    {
        EngineBasedTest::SetUp();
        EngineConf.gameplay.navigationGridCellSize = 0.5f;

        PrepareTerrainObject();
        Update(Core::Time::Delta::zero());

        sut_ = scene->GetNavigationManager();

        EXPECT_TRUE(sut_->IsProviderCreated());
        LOG_DEBUG << "Test case started.";
    }

    void PrepareTerrainObject()
    {
        if (scene->GetGameObject("Terrain"))
        {
            LOG_DEBUG << "Terrain object already exists in the scene.";
            return;
        }

        auto terrainObject     = scene->CreateGameObject("Terrain");
        auto& terrainComponent = terrainObject->AddComponent<TerrainRendererComponent>();
        Utils::Image heightMapImage(14, 14, 1);
        heightMapImage.allocateImage<float>();
        float tiledSize = 10.f;
        heightMap_      = std::make_unique<HeightMap>(*graphicsApi, TextureParameters{}, File{}, std::move(heightMapImage));
        terrainComponent.setTexture(*heightMap_, tiledSize, TerrainTextureType::heightmap);

        terrainObject->SetLayer(static_cast<uint32_t>(Layer::Terrain));
        terrainObject->SetWorldScale(vec3(14));
        scene->AddGameObject(std::move(terrainObject));
        scene->ProcessEvents();
    }

    GameObject* PrepareDynamicGameObject(const std::string& name, const vec3& position, Physics::RigidbodyId rigidbodyId)
    {
        static IdType id = 0;
        EXPECT_CALL(*GetPhysicsApiMock(), CreateCapsuleColider(_, _, _, _)).WillRepeatedly(Return(id++));
        EXPECT_CALL(*GetPhysicsApiMock(), CreateRigidbody(_, _, _, _, _, _)).WillRepeatedly(Return(rigidbodyId));

        auto gameObject = scene->CreateGameObject(name);
        gameObject->AddComponent<Components::CapsuleShape>();
        gameObject->AddComponent<Components::Rigidbody>().SetIsStatic(false);
        gameObject->SetWorldPosition(position);

        auto gameObjectPtr = gameObject.get();
        scene->AddGameObject(std::move(gameObject));
        scene->ProcessEvents();

        return gameObjectPtr;
    }

    std::vector<IdType> GetObjectsInBoxMock(const vec3& queryCenter, const vec3& halfExtents,
                                            const std::vector<std::pair<Physics::RigidbodyId, vec3>>& objects)
    {
        std::vector<IdType> result;
        LOG_DEBUG << "getObjectsInBox center: " << queryCenter << " halfExtents: " << halfExtents;
        for (const auto& [id, position] : objects)
        {
            const vec3 delta = glm::abs(position - queryCenter);
            LOG_DEBUG << "Object ID: " << id << " position: " << position << " delta: " << delta;
            if (delta.x <= halfExtents.x && delta.y <= halfExtents.y && delta.z <= halfExtents.z)
            {
                result.push_back(*id);
            }
        }

        return result;
    }

    void AddWall(GridNavigation& grid, IdType obstacleId, int x, int z)
    {
        grid.InObstacleCountInNode(obstacleId, x, z);
    }
    void AddHorizontalWall(GridNavigation& grid, IdType id, int z, int fromX, int toX)
    {
        for (int x = fromX; x <= toX; ++x)
            AddWall(grid, id, x, z);
    }
    void AddVerticalWall(GridNavigation& grid, IdType id, int x, int fromZ, int toZ)
    {
        for (int z = fromZ; z <= toZ; ++z)
            AddWall(grid, id, x, z);
    }

    NavigationManager* sut_{nullptr};
    std::unique_ptr<HeightMap> heightMap_{nullptr};
};

TEST_F(NavigationManagerTests, EnemyRayCastToPlayerPositionOnEmptyField)
{
    const vec3 playerPosition(-5, 0, 0);
    const vec3 enemyPosition(6, 0, 0);

    const Physics::RigidbodyId playerPhysicsId = 100;
    const Physics::RigidbodyId enemyPhysicsId  = 101;

    auto player = PrepareDynamicGameObject("Player", playerPosition, playerPhysicsId);
    auto enemy  = PrepareDynamicGameObject("Enemy", enemyPosition, enemyPhysicsId);
    BoundingBox bb(playerPosition, playerPosition + vec3(0.5f, 1.80f, 0.5f));
    BoundingBox bb2(enemyPosition, enemyPosition + vec3(0.5f, 1.80f, 0.5f));
    EXPECT_CALL(*GetPhysicsApiMock(), getBoundingBox(playerPhysicsId)).WillOnce(Return(bb));
    EXPECT_CALL(*GetPhysicsApiMock(), getBoundingBox(enemyPhysicsId)).WillOnce(Return(bb2));

    std::vector<std::pair<Physics::RigidbodyId, vec3>> physicsObjects = {{playerPhysicsId, playerPosition},
                                                                         {enemyPhysicsId, enemyPosition}};

    EXPECT_CALL(*GetPhysicsApiMock(), getObjectsInBox(_, _))
        .WillRepeatedly(Invoke([&](const vec3& center, const vec3& halfExtents)
                               { return GetObjectsInBoxMock(center, halfExtents, physicsObjects); }));

    Update(Core::Time::Delta::zero());

    EXPECT_EQ(sut_->GetInitializedDynamicObjectsCount(), 2);
    LOG_DEBUG << sut_->GetNavigationProvider()->Dump();
    LOG_DEBUG << sut_->GetNavigationProvider()->Dump({}, enemyPosition, playerPosition);

    // prevent self collisions
    INavigationProvider::IgnoredGameObjects ignoredList = {player->GetId(), enemy->GetId()};
    EXPECT_TRUE(sut_->Raycast(enemyPosition, playerPosition, ignoredList)) << "Raycast should succeed on an empty field!";
}

TEST_F(NavigationManagerTests, ParallelPathfindingWhileDynamicObjectMoves)
{
    const Physics::RigidbodyId playerPhysicsId = 200;
    vec3 playerPosition(0.f, 0.f, 0.f);
    auto player = PrepareDynamicGameObject("Player", playerPosition, playerPhysicsId);

    auto makeBb = [](const vec3& p) { return BoundingBox(p, p + vec3(0.5f, 1.80f, 0.5f)); };

    EXPECT_CALL(*GetPhysicsApiMock(), getBoundingBox(playerPhysicsId))
        .WillRepeatedly(Invoke([&](const Physics::RigidbodyId&) { return makeBb(playerPosition); }));

    std::vector<std::pair<Physics::RigidbodyId, vec3>> physicsObjects = {{playerPhysicsId, playerPosition}};
    EXPECT_CALL(*GetPhysicsApiMock(), getObjectsInBox(_, _))
        .WillRepeatedly(Invoke([&](const vec3& center, const vec3& halfExtents)
                               { return GetObjectsInBoxMock(center, halfExtents, physicsObjects); }));

    Update(Core::Time::Delta::zero());
    EXPECT_EQ(sut_->GetInitializedDynamicObjectsCount(), 1);

    const std::vector<std::pair<vec3, vec3>> queries = {
        {{-5.f, 0.f, -5.f}, {5.f, 0.f, 5.f}}, {{5.f, 0.f, -5.f}, {-5.f, 0.f, 5.f}}, {{-5.f, 0.f, 5.f}, {5.f, 0.f, -5.f}},
        {{5.f, 0.f, 5.f}, {-5.f, 0.f, -5.f}}, {{-6.f, 0.f, 0.f}, {6.f, 0.f, 0.f}},  {{0.f, 0.f, -6.f}, {0.f, 0.f, 6.f}},
    };

    std::atomic<bool> running{true};
    std::atomic<int> completedQueries{0};
    std::atomic<int> nonEmptyPaths{0};

    constexpr int workerCount = 8;
    std::vector<std::thread> workers;
    workers.reserve(workerCount);

    for (int i = 0; i < workerCount; ++i)
    {
        workers.emplace_back(
            [&, workerIndex = i]()
            {
                while (running.load(std::memory_order_relaxed))
                {
                    const auto& [start, end] = queries[workerIndex % queries.size()];
                    std::vector<vec3> path;
                    if (workerIndex % 2 == 0)
                    {
                        path = sut_->CalculatePath(*player, end);
                    }
                    else
                    {
                        float agentRadius = 1.f;
                        path              = sut_->CalculatePath(agentRadius, start, end);
                    }

                    completedQueries.fetch_add(1, std::memory_order_relaxed);
                    if (not path.empty())
                    {
                        nonEmptyPaths.fetch_add(1, std::memory_order_relaxed);
                    }

                    sut_->Raycast(start, end, {player->GetId()});
                }
            });
    }

    constexpr int moveSteps = 40;
    for (int step = 0; step < moveSteps; ++step)
    {
        const float t  = static_cast<float>(step) / static_cast<float>(moveSteps - 1);
        playerPosition = vec3(-4.f + 8.f * t, 0.f, 0.f);
        player->SetWorldPosition(playerPosition);
        physicsObjects[0].second = playerPosition;
        Update(Core::Time::Delta::zero());
    }

    running = false;
    for (auto& worker : workers)
    {
        worker.join();
    }

    LOG_DEBUG << sut_->GetNavigationProvider()->Dump({}, queries.front().first, queries.front().second, {{'P', playerPosition}});

    LOG_DEBUG << "Parallel queries: " << completedQueries.load() << ", non-empty paths: " << nonEmptyPaths.load();

    EXPECT_GT(completedQueries.load(), workerCount);
    EXPECT_GT(nonEmptyPaths.load(), 0);
    EXPECT_TRUE(sut_->IsProviderCreated());
}

TEST_F(NavigationManagerTests, CalculateFarthestPathOnEmptyField)
{
    const Physics::RigidbodyId physicsId = 300;
    const vec3 playerPosition(0.f, 0.f, 0.f);

    auto player = PrepareDynamicGameObject("Enemy", playerPosition, physicsId);
    const BoundingBox bb(playerPosition, playerPosition + vec3(0.5f, 1.80f, 0.5f));
    EXPECT_CALL(*GetPhysicsApiMock(), getBoundingBox(physicsId)).WillRepeatedly(Return(bb));
    std::vector<std::pair<Physics::RigidbodyId, vec3>> physicsObjects = {{physicsId, playerPosition}};

    EXPECT_CALL(*GetPhysicsApiMock(), getObjectsInBox(_, _))
        .WillRepeatedly(Invoke([&](const vec3& center, const vec3& halfExtents)
                               { return GetObjectsInBoxMock(center, halfExtents, physicsObjects); }));

    Update(Core::Time::Delta::zero());
    auto path = sut_->CalculateFarthestPath(*player);

    LOG_DEBUG << sut_->GetNavigationProvider()->Dump(path, playerPosition,
                                                     path.empty() ? std::nullopt : std::optional<vec3>(path.back()));
    ASSERT_FALSE(path.empty()) << "Expected a valid escape path on an empty field";
    EXPECT_GT(glm::distance(path.back(), playerPosition), 0.5f);
    auto provider = dynamic_cast<GridNavigation*>(sut_->GetNavigationProvider().get());
    ASSERT_NE(provider, nullptr);

    for (const auto& point : path)
    {
        EXPECT_TRUE(provider->IsWalkable(point, {player->GetId()})) << "Path contains an unwalkable point: " << point;
    }
}

TEST_F(NavigationManagerTests, CalculateFarthestPathInComplexMaze)
{
    constexpr Physics::RigidbodyId playerPhysicsId = 300;
    constexpr IdType wallId                        = 999999;

    auto* player = PrepareDynamicGameObject("MazeEnemy", vec3(0.f), playerPhysicsId);

    vec3 playerPosition(0.f);

    auto makeBb = [](const vec3& p) { return BoundingBox(p, p + vec3(0.5f, 1.80f, 0.5f)); };

    EXPECT_CALL(*GetPhysicsApiMock(), getBoundingBox(playerPhysicsId))
        .WillRepeatedly(Invoke([&](const Physics::RigidbodyId&) { return makeBb(playerPosition); }));

    std::vector<std::pair<Physics::RigidbodyId, vec3>> physicsObjects = {{playerPhysicsId, playerPosition}};

    EXPECT_CALL(*GetPhysicsApiMock(), getObjectsInBox(_, _))
        .WillRepeatedly(Invoke([&](const vec3& center, const vec3& halfExtents)
                               { return GetObjectsInBoxMock(center, halfExtents, physicsObjects); }));

    Update(Core::Time::Delta::zero());

    auto grid = dynamic_cast<GridNavigation*>(sut_->GetNavigationProvider().get());

    ASSERT_NE(grid, nullptr);

    const int width  = grid->GetWidth();
    const int height = grid->GetHeight();

    ASSERT_GT(width, 10);
    ASSERT_GT(height, 10);

    const vec3 origin    = grid->GetOrigin();
    const float cellSize = grid->GetCellSize();

    // NPC starts in the lower-left area of the grid.
    constexpr int startX = 2;
    constexpr int startZ = 2;

    playerPosition = vec3(origin.x + (startX + 0.5f) * cellSize, 0.f, origin.z + (startZ + 0.5f) * cellSize);

    player->SetWorldPosition(playerPosition);
    physicsObjects[0].second = playerPosition;

    Update(Core::Time::Delta::zero());

    // Add horizontal walls with alternating openings.
    auto addHorizontalWall = [&](int z, int openingX)
    {
        for (int x = 1; x < width - 1; ++x)
        {
            if (x == openingX)
                continue;

            grid->InObstacleCountInNode(wallId, x, z);
        }
    };

    // Add vertical walls with alternating openings.
    auto addVerticalWall = [&](int x, int openingZ)
    {
        for (int z = 1; z < height - 1; ++z)
        {
            if (z == openingZ)
                continue;

            grid->InObstacleCountInNode(wallId, x, z);
        }
    };

    // Horizontal barriers force the NPC to alternate sides.
    for (int z = 5, wallIndex = 0; z < height - 2; z += 4, ++wallIndex)
    {
        const int openingX = wallIndex % 2 == 0 ? width - 2 : 1;

        addHorizontalWall(z, openingX);
    }

    // Additional vertical barriers make the route less direct.
    for (int x = 6, wallIndex = 0; x < width - 2; x += 7, ++wallIndex)
    {
        const int openingZ = wallIndex % 2 == 0 ? height - 2 : 2;

        addVerticalWall(x, openingZ);
    }

    LOG_DEBUG << sut_->GetNavigationProvider()->Dump({}, playerPosition);

    player->GetComponent<Components::CapsuleShape>()->SetRadius(0.f);

    const auto path = sut_->CalculateFarthestPath(*player);
    LOG_DEBUG << sut_->GetNavigationProvider()->Dump(path, playerPosition,
                                                     path.empty() ? std::nullopt : std::optional<vec3>(path.back()));

    ASSERT_FALSE(path.empty()) << "CalculateFarthestPath returned an empty path in the maze.";
    EXPECT_GT(path.size(), 2) << "Expected a non-trivial escape path.";
    EXPECT_GT(glm::distance(path.front(), playerPosition), 0.01f);
    EXPECT_GT(glm::distance(path.back(), playerPosition), cellSize * 5.f);

    LOG_DEBUG << "Maze path size: " << path.size();
    LOG_DEBUG << "Maze escape target: " << path.back();
}
