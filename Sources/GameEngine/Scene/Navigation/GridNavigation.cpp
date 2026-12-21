#include "GridNavigation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <stdexcept>
#include <utility>

#include "GameEngine/Components/Physics/Terrain/TerrainHeightGetter.h"
#include "GameEngine/Physics/IPhysicsApi.h"
#include "GameEngine/Physics/PhysicsApiTypes.h"
#include "GameEngine/Resources/Models/BoundingBox.h"
#include "GameEngine/Resources/Models/Model.h"
#include "Logger/Log.h"

/*
================================================================================
PATHFINDER - UNIWERSALNY ALGORYTM WYSZUKIWANIA SCIEZEK (A* / DIJKSTRA)
================================================================================

1. MODEL GRAFU
--------------

Przestrzen nawigacyjna jest reprezentowana jako graf zbudowany na podstawie
dwuwymiarowej siatki.

- Kazde pole siatki odpowiada pojedynczemu wezlowi grafu.
- Pola sasiednie tworza krawedzie reprezentujace mozliwe przejscia.
- Kazdy wezel posiada maksymalnie osmiu sasiadow:
    - 4 sasiadow ortogonalnych (gora, dol, lewo, prawo);
    - 4 sasiadow diagonalnych.
- Przeszkody oraz ograniczenia ruchu okreslaja dostepnosc krawedzi.

Algorytm operuje na indeksach wezlow, a relacje miedzy nimi wyznacza
na podstawie polozenia w siatce.

2. MODEL KOSZTOW
----------------

Kazdy wezel przechowuje trzy podstawowe wartosci:

gCost - rzeczywisty koszt najtanszej znanej drogi od wezla startowego
        do aktualnego wezla.

hCost - heurystyczne oszacowanie kosztu dotarcia z aktualnego wezla
        do wezla docelowego.

fCost - laczny priorytet wezla wykorzystywany podczas wyboru kolejnego
        elementu do przetworzenia.

Zaleznosc:

    fCost = gCost + hCost

Koszty ruchu:

    ruch ortogonalny = 100
    ruch diagonalny  = 141

Koszt przejscia jest dodawany do gCost aktualnego wezla.

Dla algorytmu A* stosowana jest heurystyka octile distance:

    dx = abs(x1 - x2)
    dy = abs(y1 - y2)

    hCost = 141 * min(dx, dy)
          + 100 * (max(dx, dy) - min(dx, dy))

Heurystyka uwzglednia koszt ruchu prostego i diagonalnego.
Przy przyjetych kosztach jest dopuszczalna, czyli nie zawyza
rzeczywistego kosztu najkrotszej drogi.

W algorytmie Dijkstry:

    hCost = 0
    fCost = gCost

3. STRUKTURY DANYCH
-------------------

Algorytm wykorzystuje nastepujace zbiory:

OPEN SET:
    Kolejka priorytetowa zawierajaca wezly oczekujace na przetworzenie.
    Priorytet wyznaczany jest na podstawie najmniejszego fCost.

CLOSED SET:
    Zbior wezlow, ktorych optymalny koszt dotarcia zostal juz ustalony
    i ktore nie wymagaja ponownego przetwarzania.

PARENT:
    Tablica przechowujaca indeks poprzednika kazdego wezla.
    Umozliwia odtworzenie trasy po zakonczeniu wyszukiwania.

G_COST:
    Tablica przechowujaca aktualnie najlepszy znany koszt dotarcia
    do kazdego wezla.

H_COST:
    Tablica przechowujaca heurystyczny koszt dotarcia do celu.

W zaleznosci od implementacji zbiory i wartosci moga byc przechowywane
bezposrednio w strukturach wezlow.

4. INICJALIZACJA WYSZUKIWANIA
-----------------------------

Przed rozpoczeciem algorytmu inicjalizowane sa dane wszystkich wezlow:

    gCost  = INF
    hCost  = 0
    parent = -1
    closed = false

Nastepnie:

    1. Wezel startowy otrzymuje gCost = 0.
    2. Dla A* obliczany jest jego hCost.
    3. Obliczany jest fCost.
    4. Wezel startowy zostaje dodany do OPEN SET.

Wyszukiwanie rozpoczyna sie od wezla startowego.

5. GLOWNA PETLA WYSZUKIWANIA
----------------------------

Algorytm wykonuje iteracyjnie nastepujace operacje:

KROK 1 - WYBOR WEZLA

    Pobierany jest wezel o najmniejszym fCost z OPEN SET.

    Jezeli kolejka jest pusta, wyszukiwanie zostaje zakonczone.

    Jezeli wezel zostal juz zamkniety, jego przetwarzanie jest pomijane.

KROK 2 - ZAMKNIECIE WEZLA

    Pobrany wezel zostaje oznaczony jako CLOSED.

    Jego koszt gCost jest ostateczny, pod warunkiem zastosowania
    dopuszczalnej heurystyki oraz standardowych warunkow A*.

KROK 3 - WARUNEK ZAKONCZENIA

    Dla A*:

        Jezeli aktualny wezel jest wezlem docelowym, algorytm konczy
        wyszukiwanie. Znaleziona zostala optymalna trasa.

    Dla Dijkstry:

        Nie wystepuje warunek osiagniecia konkretnego celu.
        Algorytm kontynuuje przetwarzanie wszystkich osiagalnych wezlow.

KROK 4 - ANALIZA SASIADOW

    Dla aktualnego wezla wyznaczani sa wszyscy potencjalni sasiedzi.

    Kazdy sasiad podlega weryfikacji:

        - czy jego wspolrzedne mieszcza sie w granicach siatki;
        - czy pole jest dostepne i nie stanowi przeszkody;
        - czy ruch nie prowadzi do niedozwolonego pola;
        - czy sasiad nie zostal juz zamkniety;
        - czy przejscie diagonalne jest dozwolone.

    Ruch diagonalny jest dopuszczalny tylko wtedy, gdy oba pola
    ortogonalne przylegajace do przekatnej sa dostepne.

    Ograniczenie to zapobiega przechodzeniu przez narozniki przeszkod.

KROK 5 - RELAKSACJA KRAWEDZI

    Dla kazdego poprawnego sasiada obliczany jest nowy koszt:

        newCost = current.gCost + movementCost

    Nastepnie porownywany jest z dotychczasowym gCost sasiada.

    Jezeli:

        newCost < neighbor.gCost

    oznacza to znalezienie korzystniejszej trasy.

    W takim przypadku aktualizowane sa:

        neighbor.gCost  = newCost
        neighbor.parent = currentNode

    Dodatkowo:

        A*:
            neighbor.hCost = octileDistance(neighbor, goal)

        Dijkstra:
            neighbor.hCost = 0

    Po aktualizacji obliczany jest priorytet:

        neighbor.fCost = neighbor.gCost + neighbor.hCost

    Wezel zostaje dodany lub ponownie umieszczony w OPEN SET,
    aby jego nowy priorytet zostal uwzgledniony.

KROK 6 - KOLEJNA ITERACJA

    Po przeanalizowaniu wszystkich sasiadow algorytm wraca do wyboru
    kolejnego wezla z OPEN SET.

    Petla trwa do momentu spelnienia warunku zakonczenia.

6. ALGORYTM A*
-------------

A* wykorzystuje koszt rzeczywisty oraz heurystyczne oszacowanie
odleglosci do konkretnego wezla docelowego.

    fCost = gCost + hCost

Dzieki heurystyce kolejne wezly wybierane sa z uwzglednieniem
zarowno dotychczas przebytej drogi, jak i szacowanego kosztu
pozostalej trasy.

Warunek zakonczenia:

    currentNode == goalNode

Przy nieujemnych kosztach krawedzi i dopuszczalnej heurystyce
algorytm gwarantuje znalezienie najkrotszej drogi, jezeli taka istnieje.

Jesli cel jest nieosiagalny, OPEN SET zostaje oprozniony
i algorytm zwraca informacje o braku rozwiazania.

7. ALGORYTM DIJKSTRY
--------------------

Dijkstra wykorzystuje wylacznie rzeczywisty koszt dotarcia do wezla.

    fCost = gCost

Poniewaz heurystyka jest rowna zero, wezly przetwarzane sa
wedlug rosnacego kosztu najkrotszej drogi od punktu startowego.

Algorytm kontynuuje dzialanie do momentu oproznienia OPEN SET.

Po zakonczeniu kazdy osiagalny wezel posiada ustalony minimalny
koszt dotarcia od wezla startowego.

W celu wyznaczenia najdalszego osiagalnego wezla wybierany jest
wezel o najwiekszym gCost sposrod wszystkich osiagalnych wezlow.

Oznacza to maksymalny koszt najkrotszej drogi od punktu startowego,
a nie najwieksza odleglosc geometryczna.

8. WYBOR NAJDALSZEGO WEZLA
--------------------------

Podczas wykonywania Dijkstry mozna sledzic wezel o najwiekszym
dotychczas ustalonym koszcie gCost.

    if (current.gCost > farthest.gCost)
        farthest = current

Po oproznieniu OPEN SET zmienna farthest wskazuje wezel
o najwiekszym koszcie najkrotszej drogi.

W przypadku rownych kosztow wybor zalezy od przyjetej strategii
rozstrzygania remisow.

9. ODTWARZANIE TRASY
--------------------

Po zakonczeniu wyszukiwania trasa odtwarzana jest na podstawie
tablicy PARENT.

Procedura:

    1. Rozpocznij od wezla docelowego.
    2. Odczytaj indeks jego rodzica.
    3. Powtarzaj operacje az do osiagniecia wezla startowego.
    4. Zapisuj kolejne wezly na liscie wynikowej.
    5. Odwroc kolejnosc listy.

Wynikiem jest uporzadkowana sciezka:

    START -> NODE_1 -> NODE_2 -> ... -> GOAL

W przypadku braku polaczenia trasa nie moze zostac odtworzona.

Uzyskana sciezka moze zostac przekazana do dodatkowego etapu
optymalizacji geometrycznej, np. wygladzania przez SmoothPath.

10. WSPOLNA IMPLEMENTACJA A* I DIJKSTRY
---------------------------------------

Oba algorytmy wykorzystuja ten sam mechanizm wyszukiwania:

    - inicjalizacje wezlow;
    - zarzadzanie OPEN SET i CLOSED SET;
    - wybor wezla o najnizszym priorytecie;
    - generowanie i walidacje sasiadow;
    - obliczanie kosztow przejsc;
    - relaksacje krawedzi;
    - aktualizacje rodzicow;
    - odtwarzanie sciezki.

Roznica pomiedzy algorytmami ogranicza sie do:

    A*:
        hCost = heuristic(current, goal)
        fCost = gCost + hCost
        warunek zakonczenia = osiagniecie celu

    Dijkstra:
        hCost = 0
        fCost = gCost
        warunek zakonczenia = oproznienie OPEN SET

Dijkstra jest szczegolnym przypadkiem A*, w ktorym heurystyka
przyjmuje wartosc zero.

Wspolna implementacja eliminuje duplikowanie logiki przeszukiwania
grafu i zapewnia identyczne zasady walidacji ruchu oraz obliczania
kosztow dla obu metod.

11. ZLOZONOSC OBLICZENIOWA
--------------------------

Dla implementacji wykorzystujacej kolejke priorytetowa oparta
na kopcu binarnym:

    V - liczba wezlow grafu
    E - liczba krawedzi grafu

Zlozonosc czasowa:

    O((V + E) log V)

Zlozonosc pamieciowa:

    O(V + E)

Dla siatki z maksymalnie osmioma sasiadami liczba krawedzi
jest proporcjonalna do liczby wezlow, dlatego:

    E = O(V)

W konsekwencji zlozonosc czasowa mozna uproscic do:

    O(V log V)

Dokladna wydajnosc zalezy rowniez od sposobu implementacji kolejki,
obslugi nieaktualnych wpisow oraz reprezentacji grafu.
================================================================================
*/

namespace GameEngine
{
namespace
{
bool IsFiniteVec3(const vec3& value)
{
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

struct GridCoordinates
{
    int x;
    int z;
};

std::optional<GridCoordinates> TryGetGridCoordinates(const vec3& worldPosition, int width, int height, float cellSize,
                                                     const vec3& origin)
{
    if (width <= 0 || height <= 0 || !std::isfinite(cellSize) || cellSize <= 0.0f || !IsFiniteVec3(worldPosition))
        return std::nullopt;

    const double localX = (static_cast<double>(worldPosition.x) - static_cast<double>(origin.x)) / static_cast<double>(cellSize);
    const double localZ = (static_cast<double>(worldPosition.z) - static_cast<double>(origin.z)) / static_cast<double>(cellSize);
    if (!std::isfinite(localX) || !std::isfinite(localZ))
        return std::nullopt;

    const double gridX = std::floor(localX);
    const double gridZ = std::floor(localZ);
    if (gridX < 0.0 || gridX >= static_cast<double>(width) || gridZ < 0.0 || gridZ >= static_cast<double>(height))
        return std::nullopt;

    return GridCoordinates{static_cast<int>(gridX), static_cast<int>(gridZ)};
}

struct GridRange
{
    int startX{0};
    int endX{-1};
    int startZ{0};
    int endZ{-1};
};

bool IsValidGridRangeInput(double worldMinX, double worldMaxX, double worldMinZ, double worldMaxZ, int width, int height,
                           float cellSize, const vec3& origin)
{
    return width > 0 && height > 0 && std::isfinite(cellSize) && cellSize > 0.0f && std::isfinite(worldMinX) &&
           std::isfinite(worldMaxX) && std::isfinite(worldMinZ) && std::isfinite(worldMaxZ) && IsFiniteVec3(origin);
}

void NormalizeBounds(double& minX, double& maxX, double& minZ, double& maxZ)
{
    if (minX > maxX)
        std::swap(minX, maxX);
    if (minZ > maxZ)
        std::swap(minZ, maxZ);
}

bool IntersectsNavigationGrid(double minX, double maxX, double minZ, double maxZ, int width, int height, float cellSize,
                              const vec3& origin)
{
    const double gridMinX = static_cast<double>(origin.x);
    const double gridMinZ = static_cast<double>(origin.z);
    const double gridMaxX = gridMinX + static_cast<double>(width) * static_cast<double>(cellSize);
    const double gridMaxZ = gridMinZ + static_cast<double>(height) * static_cast<double>(cellSize);

    return !(maxX < gridMinX || minX > gridMaxX || maxZ < gridMinZ || minZ > gridMaxZ);
}

int ToClampedGridIndex(double worldPosition, double gridOrigin, double cellSize, int dimension)
{
    const double rawIndex = std::floor((worldPosition - gridOrigin) / cellSize);
    if (rawIndex <= 0.0)
        return 0;
    if (rawIndex >= static_cast<double>(dimension - 1))
        return dimension - 1;
    return static_cast<int>(rawIndex);
}

// Converts a world-space AABB to a clamped, inclusive grid range.
bool TryGetGridRange(double worldMinX, double worldMaxX, double worldMinZ, double worldMaxZ, int width, int height,
                     float cellSize, const vec3& origin, GridRange& result)
{
    if (!IsValidGridRangeInput(worldMinX, worldMaxX, worldMinZ, worldMaxZ, width, height, cellSize, origin))
        return false;

    NormalizeBounds(worldMinX, worldMaxX, worldMinZ, worldMaxZ);
    if (!IntersectsNavigationGrid(worldMinX, worldMaxX, worldMinZ, worldMaxZ, width, height, cellSize, origin))
        return false;

    const double gridOriginX = static_cast<double>(origin.x);
    const double gridOriginZ = static_cast<double>(origin.z);
    const double cell        = static_cast<double>(cellSize);
    result.startX            = ToClampedGridIndex(worldMinX, gridOriginX, cell, width);
    result.endX              = ToClampedGridIndex(worldMaxX, gridOriginX, cell, width);
    result.startZ            = ToClampedGridIndex(worldMinZ, gridOriginZ, cell, height);
    result.endZ              = ToClampedGridIndex(worldMaxZ, gridOriginZ, cell, height);
    return result.startX <= result.endX && result.startZ <= result.endZ;
}

template <typename IgnoredGameObjects>
bool IsValidWalkabilityQuery(const std::vector<NavNode>& nodes, int width, int height, float cellSize, float agentRadius, int x,
                             int z, const IgnoredGameObjects& ignoredGameObjects)
{
    if (width <= 0 || height <= 0 || !std::isfinite(cellSize) || cellSize <= 0.0f)
        return false;
    if (!std::isfinite(agentRadius) || agentRadius < 0.0f)
        return false;
    if (x < 0 || x >= width || z < 0 || z >= height)
        return false;

    const size_t index = static_cast<size_t>(z) * static_cast<size_t>(width) + static_cast<size_t>(x);
    return index < nodes.size() && nodes[index].IsWalkable(ignoredGameObjects);
}

bool IsAgentCenterInsideGrid(int x, int z, int width, int height, double cellSize, double radius)
{
    const double centerX    = (static_cast<double>(x) + 0.5) * cellSize;
    const double centerZ    = (static_cast<double>(z) + 0.5) * cellSize;
    const double gridWidth  = static_cast<double>(width) * cellSize;
    const double gridHeight = static_cast<double>(height) * cellSize;

    return centerX - radius >= 0.0 && centerZ - radius >= 0.0 && centerX + radius <= gridWidth && centerZ + radius <= gridHeight;
}

int GetAgentObstacleSearchRange(float agentRadius, float cellSize, int width, int height)
{
    const double rawRange      = std::ceil(static_cast<double>(agentRadius) / static_cast<double>(cellSize)) + 1.0;
    const int maxGridDimension = std::max(width, height);
    return rawRange >= static_cast<double>(maxGridDimension) ? maxGridDimension : static_cast<int>(rawRange);
}

struct ObstacleSearchBounds
{
    int64_t minX;
    int64_t maxX;
    int64_t minZ;
    int64_t maxZ;
};

ObstacleSearchBounds GetObstacleSearchBounds(int x, int z, int searchRange, int width, int height)
{
    return {
        std::max<int64_t>(0, static_cast<int64_t>(x) - searchRange),
        std::min<int64_t>(width - 1, static_cast<int64_t>(x) + searchRange),
        std::max<int64_t>(0, static_cast<int64_t>(z) - searchRange),
        std::min<int64_t>(height - 1, static_cast<int64_t>(z) + searchRange),
    };
}

bool CircleOverlapsCell(double centerX, double centerZ, double radiusSquared, double cellSize, int64_t cellX, int64_t cellZ)
{
    const double cellMinX = static_cast<double>(cellX) * cellSize;
    const double cellMaxX = cellMinX + cellSize;
    const double cellMinZ = static_cast<double>(cellZ) * cellSize;
    const double cellMaxZ = cellMinZ + cellSize;

    const double closestX = std::clamp(centerX, cellMinX, cellMaxX);
    const double closestZ = std::clamp(centerZ, cellMinZ, cellMaxZ);
    const double deltaX   = centerX - closestX;
    const double deltaZ   = centerZ - closestZ;
    return deltaX * deltaX + deltaZ * deltaZ <= radiusSquared;
}

bool IsCircleClearOfObstacles(const std::vector<NavNode>& nodes, int width, double cellSize, double centerX, double centerZ,
                              double radius, const ObstacleSearchBounds& bounds, const std::vector<IdType>& ignoredGameObjects)
{
    const double radiusSquared = radius * radius;

    for (int64_t z = bounds.minZ; z <= bounds.maxZ; ++z)
    {
        for (int64_t x = bounds.minX; x <= bounds.maxX; ++x)
        {
            const size_t index = static_cast<size_t>(z) * static_cast<size_t>(width) + static_cast<size_t>(x);
            if (index >= nodes.size())
                return false;
            if (nodes[index].IsWalkable(ignoredGameObjects))
                continue;
            if (CircleOverlapsCell(centerX, centerZ, radiusSquared, cellSize, x, z))
                return false;
        }
    }

    return true;
}

template <typename IgnoredGameObjects>
bool HasAgentRadiusClearance(const std::vector<NavNode>& nodes, int width, int height, float cellSize, float agentRadius, int x,
                             int z, const IgnoredGameObjects& ignoredGameObjects)
{
    const double cell    = static_cast<double>(cellSize);
    const double radius  = static_cast<double>(agentRadius);
    const double centerX = (static_cast<double>(x) + 0.5) * cell;
    const double centerZ = (static_cast<double>(z) + 0.5) * cell;

    // The complete agent circle must stay inside the baked navigation area.
    if (!IsAgentCenterInsideGrid(x, z, width, height, cell, radius))
        return false;

    const int searchRange = GetAgentObstacleSearchRange(agentRadius, cellSize, width, height);
    const auto bounds     = GetObstacleSearchBounds(x, z, searchRange, width, height);
    return IsCircleClearOfObstacles(nodes, width, cell, centerX, centerZ, radius, bounds, ignoredGameObjects);
}

template <typename IgnoredGameObjects>
bool IsCellWalkableForAgent(const std::vector<NavNode>& nodes, int width, int height, float cellSize, float agentRadius, int x,
                            int z, const IgnoredGameObjects& ignoredGameObjects)
{
    if (!IsValidWalkabilityQuery(nodes, width, height, cellSize, agentRadius, x, z, ignoredGameObjects))
        return false;

    // A zero-radius agent preserves point-agent walkability semantics.
    if (agentRadius == 0.0f)
        return true;

    return HasAgentRadiusClearance(nodes, width, height, cellSize, agentRadius, x, z, ignoredGameObjects);
}

constexpr std::array<std::pair<int, int>, 8> GridDirections = {{
    {-1, 0},
    {1, 0},
    {0, -1},
    {0, 1},
    {-1, -1},
    {-1, 1},
    {1, -1},
    {1, 1},
}};
constexpr uint32_t StraightMovementCost                     = 100;
constexpr uint32_t DiagonalMovementCost                     = 141;

struct PathSearchResult
{
    int pathEndIndex{-1};
    int farthestIndex{-1};
    uint32_t farthestCost{0};
    size_t reachableNodeCount{0};
    bool targetReached{false};
};

struct MeshCollisionData
{
    mat4 inverseWorldTransform;
    BoundingBox localBounds;
};

std::vector<MeshCollisionData> BuildMeshCollisionData(Model& model, const mat4& modelTransform)
{
    std::vector<MeshCollisionData> meshData;
    for (const auto& mesh : model.GetMeshes())
    {
        const auto meshWorldTransform = modelTransform * mesh.GetMeshTransform();
        meshData.push_back({glm::inverse(meshWorldTransform), mesh.getBoundingBox()});
    }
    return meshData;
}

bool DoesMeshOccupyCell(const BoundingBox& cellBounds, const std::vector<MeshCollisionData>& meshData)
{
    for (const auto& mesh : meshData)
    {
        const auto localCellBounds = cellBounds.transformed(mesh.inverseWorldTransform);
        if (mesh.localBounds.intersects(localCellBounds))
            return true;
    }
    return false;
}

std::vector<int> FindModelObstacleCells(const GridRange& range, int gridWidth, float cellSize, const vec3& origin,
                                        const std::vector<MeshCollisionData>& meshData)
{
    std::vector<int> hitIndices;
    const float halfCell = cellSize * 0.5f;

    for (int x = range.startX; x <= range.endX; ++x)
    {
        for (int z = range.startZ; z <= range.endZ; ++z)
        {
            const vec3 cellCenter(origin.x + x * cellSize + halfCell, 0.0f, origin.z + z * cellSize + halfCell);
            const BoundingBox cellBounds(cellCenter - vec3(halfCell), cellCenter + vec3(halfCell));
            if (DoesMeshOccupyCell(cellBounds, meshData))
                hitIndices.push_back(z * gridWidth + x);
        }
    }

    return hitIndices;
}

struct PhysicsCellQuery
{
    int x;
    int z;
    int index;
    float height;
};

std::vector<int> FindPhysicsObstacleCells(const std::vector<NavNode>& nodes, std::shared_mutex& nodesMutex, int gridWidth,
                                          const GridRange& range, float cellSize, const vec3& origin,
                                          Physics::IPhysicsApi& physicsApi, IdType rigidBodyId)
{
    std::vector<PhysicsCellQuery> queries;
    const size_t queryWidth  = static_cast<size_t>(range.endX - range.startX + 1);
    const size_t queryHeight = static_cast<size_t>(range.endZ - range.startZ + 1);
    queries.reserve(queryWidth * queryHeight);

    {
        std::shared_lock nodesLock(nodesMutex);
        for (int z = range.startZ; z <= range.endZ; ++z)
        {
            for (int x = range.startX; x <= range.endX; ++x)
            {
                const int index = z * gridWidth + x;
                queries.push_back({x, z, index, nodes[static_cast<size_t>(index)].height});
            }
        }
    }

    const vec3 halfExtents(cellSize * 0.5f);
    std::vector<int> hitIndices;
    for (const auto& query : queries)
    {
        const vec3 cellCenter(origin.x + query.x * cellSize + cellSize * 0.5f, query.height,
                              origin.z + query.z * cellSize + cellSize * 0.5f);
        const auto hitObjects = physicsApi.getObjectsInBox(cellCenter, halfExtents);
        if (std::find(hitObjects.begin(), hitObjects.end(), rigidBodyId) != hitObjects.end())
            hitIndices.push_back(query.index);
    }

    return hitIndices;
}

class GridLineOfSight
{
public:
    GridLineOfSight(const std::vector<NavNode>& gridNodes, int gridWidth, int gridHeight, float gridCellSize,
                    const vec3& gridOrigin, float radius, const std::vector<IdType>& ignoredObjects)
        : nodes(gridNodes)
        , width(gridWidth)
        , height(gridHeight)
        , cellSize(gridCellSize)
        , origin(gridOrigin)
        , agentRadius(radius)
        , ignoredGameObjects(ignoredObjects)
    {
    }

    bool IsVisible(const vec3& start, const vec3& end)
    {
        if (!IsValidQuery(start, end))
            return false;
        if (!TryInitializeTraversal(start, end))
            return false;
        if (!IsCurrentCellWalkable())
            return false;
        if (HasReachedEnd())
            return true;

        return TraverseGridLine();
    }

private:
    bool IsValidQuery(const vec3& start, const vec3& end) const
    {
        return width > 0 && height > 0 && std::isfinite(cellSize) && cellSize > 0.0f && IsFiniteVec3(start) &&
               IsFiniteVec3(end) && std::isfinite(agentRadius) && agentRadius >= 0.0f;
    }

    bool TryInitializeTraversal(const vec3& start, const vec3& end)
    {
        const double cell = static_cast<double>(cellSize);
        startGridX        = (static_cast<double>(start.x) - origin.x) / cell;
        startGridZ        = (static_cast<double>(start.z) - origin.z) / cell;
        endGridX          = (static_cast<double>(end.x) - origin.x) / cell;
        endGridZ          = (static_cast<double>(end.z) - origin.z) / cell;

        if (!AreGridCoordinatesFinite())
            return false;
        if (!AreEndpointsInsideGrid())
            return false;

        InitializeCellCoordinates();
        InitializeStepDirections();
        InitializeBoundaryCrossings();
        InitializeBoundaryLineFlags();
        return true;
    }

    bool AreGridCoordinatesFinite() const
    {
        return std::isfinite(startGridX) && std::isfinite(startGridZ) && std::isfinite(endGridX) && std::isfinite(endGridZ);
    }

    bool AreEndpointsInsideGrid() const
    {
        // The upper/right edge is outside the grid, matching GetIndexFromWorldPos.
        return IsInsideGrid(startGridX, startGridZ) && IsInsideGrid(endGridX, endGridZ);
    }

    bool IsInsideGrid(double x, double z) const
    {
        return x >= 0.0 && x < width && z >= 0.0 && z < height;
    }

    void InitializeCellCoordinates()
    {
        x    = static_cast<int>(std::floor(startGridX));
        z    = static_cast<int>(std::floor(startGridZ));
        endX = static_cast<int>(std::floor(endGridX));
        endZ = static_cast<int>(std::floor(endGridZ));
    }

    void InitializeStepDirections()
    {
        const double deltaWorldX = endGridX - startGridX;
        const double deltaWorldZ = endGridZ - startGridZ;
        stepX                    = GetStepDirection(deltaWorldX);
        stepZ                    = GetStepDirection(deltaWorldZ);
        deltaX                   = stepX == 0 ? Infinity() : 1.0 / std::abs(deltaWorldX);
        deltaZ                   = stepZ == 0 ? Infinity() : 1.0 / std::abs(deltaWorldZ);
    }

    static int GetStepDirection(double delta)
    {
        return delta > 0.0 ? 1 : (delta < 0.0 ? -1 : 0);
    }

    void InitializeBoundaryCrossings()
    {
        const double nextBoundaryX = stepX > 0 ? static_cast<double>(x + 1) : static_cast<double>(x);
        const double nextBoundaryZ = stepZ > 0 ? static_cast<double>(z + 1) : static_cast<double>(z);

        maxX = stepX == 0 ? Infinity() : (nextBoundaryX - startGridX) / (endGridX - startGridX);
        maxZ = stepZ == 0 ? Infinity() : (nextBoundaryZ - startGridZ) / (endGridZ - startGridZ);
        maxX = std::max(0.0, maxX);
        maxZ = std::max(0.0, maxZ);
    }

    void InitializeBoundaryLineFlags()
    {
        constexpr double boundaryEpsilon = 1e-8;
        verticalBoundaryLine             = stepX == 0 && std::abs(startGridX - std::round(startGridX)) <= boundaryEpsilon;
        horizontalBoundaryLine           = stepZ == 0 && std::abs(startGridZ - std::round(startGridZ)) <= boundaryEpsilon;
    }

    bool HasReachedEnd() const
    {
        return x == endX && z == endZ;
    }

    bool TraverseGridLine()
    {
        const size_t maxIterations = static_cast<size_t>(width) + static_cast<size_t>(height) + 2u;
        size_t iterations          = 0;

        while (!HasReachedEnd())
        {
            if (++iterations > maxIterations)
                return false;
            if (!AdvanceToNextCell())
                return false;
            if (!IsCurrentCellWalkable())
                return false;
        }

        return true;
    }

    bool AdvanceToNextCell()
    {
        if (CrossesGridCorner())
            return AdvanceAcrossCorner();
        if (maxX < maxZ)
            return AdvanceAlongX();
        return AdvanceAlongZ();
    }

    bool CrossesGridCorner() const
    {
        if (!std::isfinite(maxX) || !std::isfinite(maxZ))
            return false;

        constexpr double cornerEpsilon = 1e-10;
        const double scale             = std::max(1.0, std::max(std::abs(maxX), std::abs(maxZ)));
        return std::abs(maxX - maxZ) <= cornerEpsilon * scale;
    }

    bool AdvanceAcrossCorner()
    {
        if (stepX != 0 && !IsCellWalkable(x + stepX, z))
            return false;
        if (stepZ != 0 && !IsCellWalkable(x, z + stepZ))
            return false;

        x += stepX;
        z += stepZ;
        maxX += deltaX;
        maxZ += deltaZ;
        return true;
    }

    bool AdvanceAlongX()
    {
        x += stepX;
        maxX += deltaX;
        return true;
    }

    bool AdvanceAlongZ()
    {
        z += stepZ;
        maxZ += deltaZ;
        return true;
    }

    bool IsCurrentCellWalkable() const
    {
        if (!IsCellWalkable(x, z))
            return false;
        if (verticalBoundaryLine && !IsCellWalkable(x - 1, z))
            return false;
        if (horizontalBoundaryLine && !IsCellWalkable(x, z - 1))
            return false;
        if (verticalBoundaryLine && horizontalBoundaryLine && !IsCellWalkable(x - 1, z - 1))
            return false;
        return true;
    }

    bool IsCellWalkable(int cellX, int cellZ) const
    {
        return IsCellWalkableForAgent(nodes, width, height, cellSize, GetLineClearanceRadius(), cellX, cellZ, ignoredGameObjects);
    }

    float GetLineClearanceRadius() const
    {
        constexpr float cellCenterPadding = 0.70710678118f;
        return agentRadius > 0.0f ? agentRadius + cellSize * cellCenterPadding : 0.0f;
    }

    static double Infinity()
    {
        return std::numeric_limits<double>::infinity();
    }

private:
    const std::vector<NavNode>& nodes;
    int width;
    int height;
    float cellSize;
    const vec3& origin;
    float agentRadius;
    const std::vector<IdType>& ignoredGameObjects;

    double startGridX{0.0};
    double startGridZ{0.0};
    double endGridX{0.0};
    double endGridZ{0.0};
    int x{0};
    int z{0};
    int endX{0};
    int endZ{0};
    int stepX{0};
    int stepZ{0};
    double deltaX{0.0};
    double deltaZ{0.0};
    double maxX{0.0};
    double maxZ{0.0};
    bool verticalBoundaryLine{false};
    bool horizontalBoundaryLine{false};
};

class GridDumpRenderer
{
public:
    GridDumpRenderer(const std::vector<NavNode>& gridNodes, int gridWidth, int gridHeight, const vec3& gridOrigin,
                     float gridCellSize)
        : nodes(gridNodes)
        , width(gridWidth)
        , height(gridHeight)
        , origin(gridOrigin)
        , cellSize(gridCellSize)
    {
    }

    std::string Render(const std::vector<vec3>& path, const std::optional<vec3>& start, const std::optional<vec3>& end,
                       const std::vector<std::pair<char, vec3>>& objects) const
    {
        if (!IsValidGrid())
            return InvalidGridMessage();

        auto display = CreateGrid();
        MarkBlockedCells(display);
        MarkPath(display, path);
        MarkObjects(display, objects);
        MarkOptionalPosition(display, start, 'S');
        MarkOptionalPosition(display, end, 'T');
        return BuildOutput(display);
    }

private:
    bool IsValidGrid() const
    {
        return width > 0 && height > 0 && std::isfinite(cellSize) && cellSize > 0.0f;
    }

    static std::string InvalidGridMessage()
    {
        return "\n--- GRID VISUALIZATION ---\n<invalid grid>\n--------------------------";
    }

    std::vector<std::string> CreateGrid() const
    {
        return std::vector<std::string>(static_cast<size_t>(height), std::string(static_cast<size_t>(width), '.'));
    }

    void MarkBlockedCells(std::vector<std::string>& display) const
    {
        for (int z = 0; z < height; ++z)
        {
            for (int x = 0; x < width; ++x)
            {
                const size_t index = GetNodeIndex(x, z);
                if (index < nodes.size() && !nodes[index].IsWalkable())
                    display[static_cast<size_t>(z)][static_cast<size_t>(x)] = '#';
            }
        }
    }

    size_t GetNodeIndex(int x, int z) const
    {
        return static_cast<size_t>(z) * static_cast<size_t>(width) + static_cast<size_t>(x);
    }

    void MarkPath(std::vector<std::string>& display, const std::vector<vec3>& path) const
    {
        for (size_t index = 1; index < path.size(); ++index)
            MarkLine(display, path[index - 1], path[index]);
    }

    void MarkObjects(std::vector<std::string>& display, const std::vector<std::pair<char, vec3>>& objects) const
    {
        for (const auto& [symbol, position] : objects)
            MarkPosition(display, position, symbol);
    }

    void MarkOptionalPosition(std::vector<std::string>& display, const std::optional<vec3>& position, char symbol) const
    {
        if (position.has_value())
            MarkPosition(display, *position, symbol);
    }

    void MarkPosition(std::vector<std::string>& display, const vec3& position, char symbol) const
    {
        int x = -1;
        int z = -1;
        if (!TryGetGridCell(position, x, z))
            return;

        display[static_cast<size_t>(z)][static_cast<size_t>(x)] = symbol;
    }

    bool TryGetGridCell(const vec3& position, int& x, int& z) const
    {
        if (!IsFiniteVec3(position))
            return false;

        const double gridX = std::floor((static_cast<double>(position.x) - origin.x) / cellSize);
        const double gridZ = std::floor((static_cast<double>(position.z) - origin.z) / cellSize);
        if (gridX < 0.0 || gridX >= width || gridZ < 0.0 || gridZ >= height)
            return false;

        x = static_cast<int>(gridX);
        z = static_cast<int>(gridZ);
        return true;
    }

    void MarkLine(std::vector<std::string>& display, const vec3& from, const vec3& to) const
    {
        int x    = -1;
        int z    = -1;
        int endX = -1;
        int endZ = -1;
        if (!TryGetGridCell(from, x, z) || !TryGetGridCell(to, endX, endZ))
            return;

        const int distanceX = std::abs(endX - x);
        const int distanceZ = std::abs(endZ - z);
        const int stepX     = x < endX ? 1 : -1;
        const int stepZ     = z < endZ ? 1 : -1;
        int error           = distanceX - distanceZ;

        while (true)
        {
            MarkPathCell(display, x, z);
            if (x == endX && z == endZ)
                return;
            AdvanceLine(error, distanceX, distanceZ, stepX, stepZ, x, z);
        }
    }

    static void AdvanceLine(int& error, int distanceX, int distanceZ, int stepX, int stepZ, int& x, int& z)
    {
        const int twiceError = 2 * error;
        if (twiceError > -distanceZ)
        {
            error -= distanceZ;
            x += stepX;
        }
        if (twiceError < distanceX)
        {
            error += distanceX;
            z += stepZ;
        }
    }

    void MarkPathCell(std::vector<std::string>& display, int x, int z) const
    {
        auto& cell = display[static_cast<size_t>(z)][static_cast<size_t>(x)];
        if (cell == '.')
            cell = '*';
    }

    std::string BuildOutput(const std::vector<std::string>& display) const
    {
        std::string output = "\n--- GRID VISUALIZATION ---\n. = Walkable, # = Blocked, * = Path, S = Start, T = Target\n";
        for (int z = height - 1; z >= 0; --z)
            output += display[static_cast<size_t>(z)] + "\n";
        output += "--------------------------";
        return output;
    }

private:
    const std::vector<NavNode>& nodes;
    int width;
    int height;
    const vec3& origin;
    float cellSize;
};

}  // namespace

struct GridNavigation::SearchWorkspaceLease
{
    SearchWorkspaceLease(GridNavigation& navigation, size_t nodeCount);
    ~SearchWorkspaceLease() noexcept;

    SearchWorkspaceLease(const SearchWorkspaceLease&)            = delete;
    SearchWorkspaceLease& operator=(const SearchWorkspaceLease&) = delete;

    GridNavigation& owner;
    std::unique_ptr<SearchWorkspace> workspace;
};

// One search engine supports both algorithms:
// - a target enables the heuristic (A*);
// - no target means h = 0 and the search becomes Dijkstra.
class GridNavigation::Pathfinder
{
public:
    Pathfinder(GridNavigation& navigation, SearchWorkspace& workspace, float radius, const std::vector<IdType>& ignoredObjects)
        : grid(navigation)
        , searchWorkspace(workspace)
        , agentRadius(radius)
        , ignoredGameObjects(ignoredObjects)
    {
    }

    PathSearchResult FindPathToTarget(int startNodeIndex, int targetNodeIndex)
    {
        return Search(startNodeIndex, targetNodeIndex);
    }

    PathSearchResult FindFarthestReachable(int startNodeIndex)
    {
        return Search(startNodeIndex, std::nullopt);
    }

private:
    PathSearchResult Search(int startNodeIndex, std::optional<int> targetNodeIndex)
    {
        targetIndex = targetNodeIndex;
        result      = {};
        BeginSearch(startNodeIndex);

        int currentIndex = -1;
        while (TryPopNextNode(currentIndex))
        {
            UpdateFarthestNode(currentIndex);
            if (HasReachedTarget(currentIndex))
                return BuildTargetResult(currentIndex);

            CloseNode(currentIndex);
            UpdateBestPartialNode(currentIndex);
            ExploreNeighbors(currentIndex);
        }

        return BuildExhaustedSearchResult(startNodeIndex);
    }

    void BeginSearch(int startIndex)
    {
        generation = StartNewGeneration();
        ClearOpenSet();
        InitializeStartNode(startIndex);
        InitializePathEndpoints(startIndex);
        PushOpenNode(startIndex);
    }

    uint32_t StartNewGeneration()
    {
        auto& currentGeneration = searchWorkspace.searchGeneration;
        if (currentGeneration == std::numeric_limits<uint32_t>::max())
        {
            ResetSearchGenerations();
            currentGeneration = 1;
        }
        else
        {
            ++currentGeneration;
        }
        return currentGeneration;
    }

    void ResetSearchGenerations()
    {
        for (auto& state : searchWorkspace.searchState)
        {
            state.seenGeneration   = 0;
            state.closedGeneration = 0;
        }
    }

    void ClearOpenSet()
    {
        searchWorkspace.openHeapBuffer.clear();
    }

    void InitializeStartNode(int startIndex)
    {
        auto& startState          = StateAt(startIndex);
        startState.gCost          = 0;
        startState.hCost          = CalculateHeuristic(startIndex);
        startState.parent         = -1;
        startState.seenGeneration = generation;
    }

    void InitializePathEndpoints(int startIndex)
    {
        result.farthestIndex = startIndex;
        result.farthestCost  = 0;
        bestPartialIndex     = startIndex;
        bestHeuristicCost    = StateAt(startIndex).hCost;
    }

    uint32_t CalculateHeuristic(int index) const
    {
        if (!targetIndex.has_value())
            return 0;

        const auto& node   = grid.nodes[static_cast<size_t>(index)];
        const auto& target = grid.nodes[static_cast<size_t>(*targetIndex)];
        return grid.GetDistance(node.x, node.y, target.x, target.y);
    }

    uint32_t CalculatePriority(const SearchNodeState& state) const
    {
        return SaturatingAdd(state.gCost, state.hCost);
    }

    void PushOpenNode(int index)
    {
        const auto& state = StateAt(index);
        auto& openNodes   = searchWorkspace.openHeapBuffer;
        openNodes.push_back({CalculatePriority(state), state.hCost, index});
        std::push_heap(openNodes.begin(), openNodes.end(), std::greater<OpenNode>{});
    }

    bool TryPopNextNode(int& index)
    {
        auto& openNodes = searchWorkspace.openHeapBuffer;
        while (!openNodes.empty())
        {
            std::pop_heap(openNodes.begin(), openNodes.end(), std::greater<OpenNode>{});
            const int candidateIndex = openNodes.back().index;
            openNodes.pop_back();

            if (IsClosed(candidateIndex))
                continue;

            index = candidateIndex;
            return true;
        }
        return false;
    }

    bool HasReachedTarget(int index) const
    {
        return targetIndex.has_value() && index == *targetIndex;
    }

    void CloseNode(int index)
    {
        StateAt(index).closedGeneration = generation;
    }

    void UpdateFarthestNode(int index)
    {
        const uint32_t currentCost = StateAt(index).gCost;
        if (currentCost <= result.farthestCost)
            return;

        result.farthestCost  = currentCost;
        result.farthestIndex = index;
    }

    void UpdateBestPartialNode(int index)
    {
        if (!targetIndex.has_value())
            return;

        const uint32_t heuristicCost = StateAt(index).hCost;
        if (heuristicCost >= bestHeuristicCost)
            return;

        bestHeuristicCost = heuristicCost;
        bestPartialIndex  = index;
    }

    void ExploreNeighbors(int currentIndex)
    {
        const auto& currentNode = grid.nodes[static_cast<size_t>(currentIndex)];
        for (const auto& [offsetX, offsetZ] : GridDirections)
            TryVisitNeighbor(currentIndex, currentNode.x, currentNode.y, offsetX, offsetZ);
    }

    void TryVisitNeighbor(int currentIndex, int currentX, int currentZ, int offsetX, int offsetZ)
    {
        const int neighborX = currentX + offsetX;
        const int neighborZ = currentZ + offsetZ;
        if (!IsInsideGrid(neighborX, neighborZ))
            return;

        const int neighborIndex = neighborZ * grid.width + neighborX;
        if (IsClosed(neighborIndex) || !IsWalkable(neighborX, neighborZ))
            return;
        if (IsDiagonalMove(offsetX, offsetZ) && !CanMoveDiagonally(currentX, currentZ, neighborX, neighborZ))
            return;

        RelaxNeighbor(currentIndex, neighborIndex, offsetX, offsetZ);
    }

    bool IsInsideGrid(int x, int z) const
    {
        return x >= 0 && x < grid.width && z >= 0 && z < grid.height;
    }

    bool IsWalkable(int x, int z) const
    {
        return IsCellWalkableForAgent(grid.nodes, grid.width, grid.height, grid.cellSize, agentRadius, x, z, ignoredGameObjects);
    }

    bool CanMoveDiagonally(int fromX, int fromZ, int toX, int toZ) const
    {
        return IsWalkable(toX, fromZ) && IsWalkable(fromX, toZ);
    }

    static bool IsDiagonalMove(int offsetX, int offsetZ)
    {
        return offsetX != 0 && offsetZ != 0;
    }

    void RelaxNeighbor(int currentIndex, int neighborIndex, int offsetX, int offsetZ)
    {
        uint32_t newCost = 0;
        if (!TryCalculateNewCost(currentIndex, offsetX, offsetZ, newCost))
            return;

        auto& neighborState   = StateAt(neighborIndex);
        const bool firstVisit = neighborState.seenGeneration != generation;
        if (!firstVisit && newCost >= neighborState.gCost)
            return;

        if (firstVisit)
        {
            neighborState.hCost          = CalculateHeuristic(neighborIndex);
            neighborState.seenGeneration = generation;
        }

        neighborState.gCost  = newCost;
        neighborState.parent = currentIndex;
        PushOpenNode(neighborIndex);
    }

    bool TryCalculateNewCost(int currentIndex, int offsetX, int offsetZ, uint32_t& newCost) const
    {
        constexpr uint32_t infinity = std::numeric_limits<uint32_t>::max();
        const uint32_t stepCost     = IsDiagonalMove(offsetX, offsetZ) ? DiagonalMovementCost : StraightMovementCost;
        const uint32_t currentCost  = StateAt(currentIndex).gCost;
        if (currentCost > infinity - stepCost)
            return false;

        newCost = currentCost + stepCost;
        return true;
    }

    static uint32_t SaturatingAdd(uint32_t lhs, uint32_t rhs)
    {
        constexpr uint32_t infinity = std::numeric_limits<uint32_t>::max();
        return lhs > infinity - rhs ? infinity : lhs + rhs;
    }

    bool IsClosed(int index) const
    {
        return StateAt(index).closedGeneration == generation;
    }

    SearchNodeState& StateAt(int index)
    {
        return searchWorkspace.searchState[static_cast<size_t>(index)];
    }

    const SearchNodeState& StateAt(int index) const
    {
        return searchWorkspace.searchState[static_cast<size_t>(index)];
    }

    PathSearchResult BuildTargetResult(int targetIndexReached)
    {
        result.pathEndIndex  = targetIndexReached;
        result.targetReached = true;
        return result;
    }

    PathSearchResult BuildExhaustedSearchResult(int startNodeIndex)
    {
        if (targetIndex.has_value())
        {
            result.pathEndIndex = bestPartialIndex == startNodeIndex ? -1 : bestPartialIndex;
            return result;
        }

        result.reachableNodeCount = CountReachableNodes();
        result.pathEndIndex       = result.farthestIndex;
        return result;
    }

    size_t CountReachableNodes() const
    {
        return static_cast<size_t>(std::count_if(searchWorkspace.searchState.begin(), searchWorkspace.searchState.end(),
                                                 [this](const SearchNodeState& state)
                                                 { return state.seenGeneration == generation; }));
    }

private:
    GridNavigation& grid;
    SearchWorkspace& searchWorkspace;
    float agentRadius;
    const std::vector<IdType>& ignoredGameObjects;
    std::optional<int> targetIndex;
    uint32_t generation{0};
    int bestPartialIndex{-1};
    uint32_t bestHeuristicCost{std::numeric_limits<uint32_t>::max()};
    PathSearchResult result;
};

class GridNavigation::NearestWalkableCellSearch
{
public:
    NearestWalkableCellSearch(const GridNavigation& grid, int targetIndex, int startIndex, float radius,
                              const std::vector<IdType>& ignoredObjects)
        : navigation(grid)
        , targetX(grid.nodes[static_cast<size_t>(targetIndex)].x)
        , targetZ(grid.nodes[static_cast<size_t>(targetIndex)].y)
        , startX(grid.nodes[static_cast<size_t>(startIndex)].x)
        , startZ(grid.nodes[static_cast<size_t>(startIndex)].y)
        , agentRadius(radius)
        , ignoredGameObjects(ignoredObjects)
    {
    }

    int Find()
    {
        const int maxRadius = std::min(MaxSearchRadius, std::max(navigation.width, navigation.height));
        for (int radius = 1; radius <= maxRadius; ++radius)
        {
            if (CanStopSearching(radius))
                break;
            VisitSearchRing(radius);
        }
        return bestIndex;
    }

private:
    bool CanStopSearching(int radius) const
    {
        return bestIndex != -1 && static_cast<uint32_t>(radius) * 100u > bestTargetDistance;
    }

    void VisitSearchRing(int radius)
    {
        VisitHorizontalEdges(radius);
        VisitVerticalEdges(radius);
    }

    void VisitHorizontalEdges(int radius)
    {
        for (int offsetX = -radius; offsetX <= radius; ++offsetX)
        {
            ConsiderCell(targetX + offsetX, targetZ - radius);
            ConsiderCell(targetX + offsetX, targetZ + radius);
        }
    }

    void VisitVerticalEdges(int radius)
    {
        for (int offsetZ = -radius + 1; offsetZ <= radius - 1; ++offsetZ)
        {
            ConsiderCell(targetX - radius, targetZ + offsetZ);
            ConsiderCell(targetX + radius, targetZ + offsetZ);
        }
    }

    void ConsiderCell(int x, int z)
    {
        if (!IsInsideGrid(x, z) || !IsWalkable(x, z))
            return;

        const uint32_t targetDistance = navigation.GetDistance(x, z, targetX, targetZ);
        const uint32_t startDistance  = navigation.GetDistance(x, z, startX, startZ);
        if (!IsBetterCandidate(targetDistance, startDistance))
            return;

        bestTargetDistance = targetDistance;
        bestStartDistance  = startDistance;
        bestIndex          = z * navigation.width + x;
    }

    bool IsInsideGrid(int x, int z) const
    {
        return x >= 0 && x < navigation.width && z >= 0 && z < navigation.height;
    }

    bool IsWalkable(int x, int z) const
    {
        return IsCellWalkableForAgent(navigation.nodes, navigation.width, navigation.height, navigation.cellSize, agentRadius, x,
                                      z, ignoredGameObjects);
    }

    bool IsBetterCandidate(uint32_t targetDistance, uint32_t startDistance) const
    {
        return targetDistance < bestTargetDistance || (targetDistance == bestTargetDistance && startDistance < bestStartDistance);
    }

private:
    static constexpr int MaxSearchRadius = 64;
    const GridNavigation& navigation;
    int targetX;
    int targetZ;
    int startX;
    int startZ;
    float agentRadius;
    const std::vector<IdType>& ignoredGameObjects;
    int bestIndex{-1};
    uint32_t bestTargetDistance{std::numeric_limits<uint32_t>::max()};
    uint32_t bestStartDistance{std::numeric_limits<uint32_t>::max()};
};

class GridNavigation::PathSmoother
{
public:
    PathSmoother(const GridNavigation& grid, const std::vector<vec3>& originalPath, float radius,
                 const std::vector<IdType>& ignoredObjects)
        : navigation(grid)
        , path(originalPath)
        , agentRadius(radius)
        , ignoredGameObjects(ignoredObjects)
    {
    }

    std::vector<vec3> Smooth() const
    {
        std::vector<vec3> smoothedPath;
        smoothedPath.reserve(path.size());
        smoothedPath.push_back(path.front());

        size_t currentIndex = 0;
        while (currentIndex < path.size() - 1)
        {
            currentIndex = FindNextVisibleIndex(currentIndex);
            smoothedPath.push_back(path[currentIndex]);
        }
        return smoothedPath;
    }

private:
    size_t FindNextVisibleIndex(size_t currentIndex) const
    {
        // Visibility is not monotonic, so inspect candidates from farthest to nearest.
        for (size_t candidate = path.size() - 1; candidate > currentIndex + 1; --candidate)
        {
            if (HasLineOfSight(currentIndex, candidate))
                return candidate;
        }
        return currentIndex + 1;
    }

    bool HasLineOfSight(size_t fromIndex, size_t toIndex) const
    {
        return navigation.HasLineOfSightUnlocked(path[fromIndex], path[toIndex], agentRadius, ignoredGameObjects);
    }

private:
    const GridNavigation& navigation;
    const std::vector<vec3>& path;
    float agentRadius;
    const std::vector<IdType>& ignoredGameObjects;
};

GridNavigation::SearchWorkspaceLease::SearchWorkspaceLease(GridNavigation& navigation, size_t nodeCount)
    : owner(navigation)
{
    {
        std::lock_guard poolLock(owner.searchPoolMutex);
        if (!owner.searchWorkspaces.empty())
        {
            workspace = std::move(owner.searchWorkspaces.back());
            owner.searchWorkspaces.pop_back();
        }
    }

    if (!workspace)
        workspace = std::make_unique<SearchWorkspace>();
    if (workspace->searchState.size() != nodeCount)
        workspace->searchState.resize(nodeCount);
}

GridNavigation::SearchWorkspaceLease::~SearchWorkspaceLease() noexcept
{
    try
    {
        std::lock_guard poolLock(owner.searchPoolMutex);
        owner.searchWorkspaces.push_back(std::move(workspace));
    }
    catch (...)
    {
        // The workspace is safely discarded if the cache cannot grow.
    }
}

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

    const size_t gridWidth  = static_cast<size_t>(width);
    const size_t gridHeight = static_cast<size_t>(height);
    if (gridWidth > std::numeric_limits<size_t>::max() / gridHeight)
        throw std::length_error("GridNavigation: width * height overflows size_t.");

    const size_t nodeCount = gridWidth * gridHeight;
    // The implementation exposes and internally uses int node indices.
    if (nodeCount > static_cast<size_t>(std::numeric_limits<int>::max()))
        throw std::length_error("GridNavigation: grid is too large for int node indices.");
    if (nodeCount > nodes.max_size())
        throw std::length_error("GridNavigation: requested grid exceeds vector::max_size().");

    LOG_DEBUG << "Creating navigation grid: " << width << "x" << height << ", nodes=" << nodeCount << ", cellSize=" << cellSize
              << ", origin=" << origin.x << "," << origin.y << "," << origin.z;

    nodes.resize(nodeCount);
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width; ++x)
        {
            const size_t index = static_cast<size_t>(y) * gridWidth + static_cast<size_t>(x);
            nodes[index].x     = x;
            nodes[index].y     = y;
            nodes[index].obstacles.clear();
        }
    }

    auto initialWorkspace = std::make_unique<SearchWorkspace>();
    initialWorkspace->searchState.resize(nodeCount);
    searchWorkspaces.push_back(std::move(initialWorkspace));

    LOG_DEBUG << "--- GRID DEBUG (Size: " << width << "x" << height << ", Cell: " << cellSize << ", Origin: " << origin.x << ","
              << origin.z << ") ---";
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

namespace
{
void LogStartCellClearance(const std::vector<NavNode>& nodes, int width, int height, float cellSize, int startIndex,
                           const vec3& startPos, float agentRadius, const std::vector<IdType>& ignoredGameObjects)
{
    const auto& startNode = nodes[static_cast<size_t>(startIndex)];
    if (IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius, startNode.x, startNode.y, ignoredGameObjects))
        return;

    LOG_DEBUG << "CalculateFarthestPath: Start cell has insufficient clearance; searching for an escape route from " << startPos;
}
}  // namespace

namespace
{
void LogFarthestPathResult(const PathSearchResult& result, const std::vector<vec3>& path)
{
    LOG_DEBUG << "CalculateFarthestPath: Farthest index: " << result.farthestIndex;
    LOG_DEBUG << "CalculateFarthestPath: Farthest cost: " << result.farthestCost;
    LOG_DEBUG << "CalculateFarthestPath: Raw path size: " << path.size();
    LOG_DEBUG << "CalculateFarthestPath: Raw path end: " << path.back();
}
}  // namespace

std::vector<vec3> GridNavigation::CalculateFarthestPath(float agentRadius, const vec3& startPos,
                                                        const std::vector<IdType>& excludeGameObjectIds)
{
    if (!std::isfinite(agentRadius) || agentRadius < 0.0f)
    {
        LOG_WARN << "CalculateFarthestPath: Invalid agent radius " << agentRadius << ". Using 0.0.";
        agentRadius = 0.0f;
    }

    const int startIndex = GetIndexFromWorldPos(startPos);
    if (startIndex == -1)
    {
        LOG_WARN << "CalculateFarthestPath: Start position is outside the navigation grid: " << startPos;
        return {};
    }

    std::shared_lock nodesLock(nodesMutex);
    LogStartCellClearance(nodes, width, height, cellSize, startIndex, startPos, agentRadius, excludeGameObjectIds);

    SearchWorkspaceLease workspaceLease(*this, nodes.size());
    Pathfinder pathfinder(*this, *workspaceLease.workspace, agentRadius, excludeGameObjectIds);
    const PathSearchResult searchResult = pathfinder.FindFarthestReachable(startIndex);

    LOG_DEBUG << "CalculateFarthestPath: Reachable nodes: " << searchResult.reachableNodeCount;
    if (searchResult.pathEndIndex == -1 || searchResult.pathEndIndex == startIndex)
    {
        LOG_WARN << "CalculateFarthestPath: No reachable node beyond start position. NPC cannot escape from: " << startPos;
        return {};
    }

    auto path = RetracePath(startIndex, searchResult.pathEndIndex, workspaceLease.workspace->searchState);
    if (path.empty())
        return {};

    LogFarthestPathResult(searchResult, path);

    // SmoothPath acquires nodesMutex itself.
    nodesLock.unlock();
    auto smoothedPath = SmoothPath(path, agentRadius, excludeGameObjectIds);
    LOG_DEBUG << "CalculateFarthestPath: Smoothed path size: " << smoothedPath.size();
    return smoothedPath;
}

std::vector<vec3> GridNavigation::CalculatePathImpl(float agentRadius, const vec3& startPos, const vec3& targetPos,
                                                    const std::vector<IdType>& excludeGameObjectIds)
{
    const int startIndex = GetIndexFromWorldPos(startPos);
    int targetIndex      = GetIndexFromWorldPos(targetPos);
    if (startIndex < 0 || targetIndex < 0)
    {
        LOG_WARN << "Get index failure for startPos: " << startPos.x << "," << startPos.z << " or targetPos: " << targetPos.x
                 << "," << targetPos.z;
        return {};
    }

    std::shared_lock nodesLock(nodesMutex);
    if (!IsCellWalkableForAgent(nodes, width, height, cellSize, agentRadius, nodes[static_cast<size_t>(targetIndex)].x,
                                nodes[static_cast<size_t>(targetIndex)].y, excludeGameObjectIds))
        targetIndex = FindNearestWalkableIndex(targetIndex, startIndex, agentRadius, excludeGameObjectIds);
    if (targetIndex == -1)
    {
        LOG_DEBUG << "Target and nearby area are unwalkable";
        return {};
    }

    SearchWorkspaceLease workspaceLease(*this, nodes.size());
    Pathfinder pathfinder(*this, *workspaceLease.workspace, agentRadius, excludeGameObjectIds);
    const PathSearchResult searchResult = pathfinder.FindPathToTarget(startIndex, targetIndex);

    if (searchResult.pathEndIndex == -1)
    {
        LOG_DEBUG << "No path or partial path found";
        return {};
    }

    if (!searchResult.targetReached)
        LOG_DEBUG << "Full path not found, returning the best partial path";

    return RetracePath(startIndex, searchResult.pathEndIndex, workspaceLease.workspace->searchState);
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

vec2ui GridNavigation::WorldToGrid(const vec3& worldPosition) const
{
    const unsigned int invalid = std::numeric_limits<unsigned int>::max();
    const auto coordinates     = TryGetGridCoordinates(worldPosition, width, height, cellSize, origin);
    if (!coordinates)
        return {invalid, invalid};

    return {static_cast<unsigned int>(coordinates->x), static_cast<unsigned int>(coordinates->z)};
}

int GridNavigation::GetIndexFromWorldPos(const vec3& worldPosition) const
{
    const auto coordinates = TryGetGridCoordinates(worldPosition, width, height, cellSize, origin);
    if (!coordinates)
        return -1;

    return coordinates->z * width + coordinates->x;
}

int GridNavigation::FindNearestWalkableIndex(int targetIdx, int startIdx, float agentRadius,
                                             const IgnoredGameObjects& excludeGameObjectIds) const
{
    if (targetIdx < 0 || startIdx < 0 || static_cast<size_t>(targetIdx) >= nodes.size() ||
        static_cast<size_t>(startIdx) >= nodes.size())
        return -1;

    return NearestWalkableCellSearch(*this, targetIdx, startIdx, agentRadius, excludeGameObjectIds).Find();
}

std::vector<vec3> GridNavigation::RetracePath(int startIdx, int endIdx, const std::vector<SearchNodeState>& searchState) const
{
    std::vector<vec3> path;
    if (startIdx < 0 || endIdx < 0 || static_cast<size_t>(startIdx) >= nodes.size() ||
        static_cast<size_t>(endIdx) >= nodes.size() || searchState.size() != nodes.size())
    {
        LOG_ERROR << "RetracePath: Invalid start/end/search-state index.";
        return {};
    }

    int currentIdx = endIdx;
    size_t steps   = 0;
    while (currentIdx != startIdx)
    {
        if (currentIdx < 0 || static_cast<size_t>(currentIdx) >= nodes.size() || ++steps > searchState.size())
        {
            LOG_ERROR << "RetracePath: Invalid or cyclic parent chain.";
            return {};
        }

        const auto& node = nodes[static_cast<size_t>(currentIdx)];
        path.emplace_back(origin.x + node.x * cellSize + cellSize * 0.5f, node.height,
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
    const uint64_t diagonal  = std::min(distanceX, distanceY);
    const uint64_t straight  = std::max(distanceX, distanceY) - diagonal;
    const uint64_t result    = 141ull * diagonal + 100ull * straight;
    return result > std::numeric_limits<uint32_t>::max() ? std::numeric_limits<uint32_t>::max() : static_cast<uint32_t>(result);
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
    if (!TryGetGridRange(box.min().x, box.max().x, box.min().z, box.max().z, width, height, cellSize, origin, checkedRange))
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

    const auto sampledHeights = SampleTerrainHeights(heightGetter);
    std::unique_lock nodesLock(nodesMutex);
    ApplyTerrainHeights(gameObjectId, sampledHeights, maxSlope);
}

std::vector<std::optional<float>> GridNavigation::SampleTerrainHeights(const TerrainHeightGetter& heightGetter) const
{
    std::vector<std::optional<float>> sampledHeights(nodes.size());
    for (int z = 0; z < height; ++z)
    {
        for (int x = 0; x < width; ++x)
        {
            const size_t index       = static_cast<size_t>(z) * static_cast<size_t>(width) + static_cast<size_t>(x);
            const vec3 worldPosition = GetWorldPosFromIndex(x, z);
            sampledHeights[index]    = heightGetter.GetHeightofTerrain(worldPosition.x, worldPosition.z);
        }
    }
    return sampledHeights;
}

void GridNavigation::ApplyTerrainHeights(IdType gameObjectId, const std::vector<std::optional<float>>& sampledHeights,
                                         float maxSlope)
{
    for (int z = 0; z < height; ++z)
    {
        for (int x = 0; x < width; ++x)
        {
            const size_t index = static_cast<size_t>(z) * static_cast<size_t>(width) + static_cast<size_t>(x);
            UpdateTerrainCell(gameObjectId, x, z, sampledHeights[index], maxSlope);
        }
    }
}

void GridNavigation::UpdateTerrainCell(IdType gameObjectId, int x, int z, const std::optional<float>& sampledHeight,
                                       float maxSlope)
{
    const int currentIndex = z * width + x;
    if (!sampledHeight.has_value() || !std::isfinite(*sampledHeight))
    {
        // Do not replace obstacles belonging to other objects.
        AddObstacleToNodeIndexUnlocked(gameObjectId, currentIndex);
        return;
    }

    nodes[static_cast<size_t>(currentIndex)].height = *sampledHeight;
    nodes[static_cast<size_t>(currentIndex)].obstacles.erase(gameObjectId);

    if (x > 0)
        MarkSlopeBoundary(gameObjectId, currentIndex, currentIndex - 1, maxSlope);
    if (z > 0)
        MarkSlopeBoundary(gameObjectId, currentIndex, currentIndex - width, maxSlope);
}

void GridNavigation::MarkSlopeBoundary(IdType gameObjectId, int currentIndex, int previousIndex, float maxSlope)
{
    const float currentHeight  = nodes[static_cast<size_t>(currentIndex)].height;
    const float previousHeight = nodes[static_cast<size_t>(previousIndex)].height;
    if (std::abs(currentHeight - previousHeight) <= maxSlope)
        return;

    AddObstacleToNodeIndexUnlocked(gameObjectId, currentIndex);
    AddObstacleToNodeIndexUnlocked(gameObjectId, previousIndex);
}

vec3 GridNavigation::GetWorldPosFromIndex(int x, int y, float worldHeight) const
{
    return vec3(origin.x + x * cellSize + cellSize * 0.5f, worldHeight, origin.z + y * cellSize + cellSize * 0.5f);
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
    std::shared_lock nodesLock(nodesMutex);

    auto smoothedPath = PathSmoother(*this, path, agentRadius, ignoredGameObjects).Smooth();
    LOG_DEBUG << "Output path size " << smoothedPath.size();
    return smoothedPath;
}

bool GridNavigation::HasLineOfSight(const vec3& start, const vec3& end, const IgnoredGameObjects& ignoredGameObjects) const
{
    std::shared_lock lk(nodesMutex);
    return HasLineOfSightUnlocked(start, end, 0.0f, ignoredGameObjects);
}

bool GridNavigation::HasLineOfSightUnlocked(const vec3& start, const vec3& end, float agentRadius,
                                            const IgnoredGameObjects& ignoredGameObjects) const
{
    return GridLineOfSight(nodes, width, height, cellSize, origin, agentRadius, ignoredGameObjects).IsVisible(start, end);
}

void GridNavigation::AddObstacle(IdType gameObjectId, Model& model, const glm::mat4& modelTransform, float /*agentRadius*/)
{
    // Store the obstacle's physical bounds only. Agent clearance is applied later
    // by Pathfinder and GridLineOfSight, using the radius of the moving agent.
    const auto worldBounds = model.transformBoundingBox(modelTransform);
    GridRange range;
    if (!TryGetGridRange(worldBounds.min().x, worldBounds.max().x, worldBounds.min().z, worldBounds.max().z, width, height,
                         cellSize, origin, range))
        return;

    const auto meshData   = BuildMeshCollisionData(model, modelTransform);
    const auto hitIndices = FindModelObstacleCells(range, width, cellSize, origin, meshData);
    if (hitIndices.empty())
        return;

    std::unique_lock nodesLock(nodesMutex);
    for (int index : hitIndices)
        AddObstacleToNodeIndexUnlocked(gameObjectId, index);
}

void GridNavigation::AddObstacle(IdType gameObjectId, Physics::IPhysicsApi& api, IdType currentRigidBodyId,
                                 const BoundingBox& worldBB, float agentHeight)
{
    (void)agentHeight;  // Kept in the public interface for the physics-provider contract.

    GridRange range;
    if (!TryGetGridRange(worldBB.min().x, worldBB.max().x, worldBB.min().z, worldBB.max().z, width, height, cellSize, origin,
                         range))
        return;

    const auto hitIndices = FindPhysicsObstacleCells(nodes, nodesMutex, width, range, cellSize, origin, api, currentRigidBodyId);
    if (hitIndices.empty())
        return;

    std::unique_lock nodesLock(nodesMutex);
    for (int index : hitIndices)
        AddObstacleToNodeIndexUnlocked(gameObjectId, index);
}

bool GridNavigation::Raycast(const vec3& start, const vec3& end, const IgnoredGameObjects& ignoredGameObjects)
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
        for (auto& node : nodes)
            node.obstacles.erase(gameObjectId);
    }
}

std::string GridNavigation::Dump(const std::vector<vec3>& path, std::optional<vec3> start, std::optional<vec3> end,
                                 const std::vector<std::pair<char, vec3>>& objects) const
{
    const auto currentNodes = GetNodes();
    return GridDumpRenderer(currentNodes, GetWidth(), GetHeight(), GetOrigin(), GetCellSize()).Render(path, start, end, objects);
}

void GridNavigation::CleanUp()
{
    nodes.clear();
    affectedIdxByObjects.clear();
    searchWorkspaces.clear();
}
}  // namespace GameEngine
