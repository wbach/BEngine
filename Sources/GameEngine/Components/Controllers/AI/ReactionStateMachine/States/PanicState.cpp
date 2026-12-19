#include "PanicState.h"

#include "../ReactionStateContext.h"
#include "GameEngine/Components/Controllers/AI/AIController.h"
#include "GameEngine/Objects/GameObject.h"
#include "GameEngine/Scene/Navigation/NavigationManager.h"

namespace GameEngine
{
namespace Components
{
PanicState::PanicState(ReactionStateContext& reactionStateContext)
    : reactionStateContext{reactionStateContext}
{
}
void PanicState::onEnter()
{
    auto& currentPath = reactionStateContext.currentPath;
    currentPath = reactionStateContext.navigationManager.CalculateFarthestPath(reactionStateContext.gameObject);
    
    if (currentPath.empty())
    {
        targetPosition.reset();
        LOG_DEBUG << "[" << reactionStateContext.gameObject.GetName() << "] Panic: unable to find escape path";
        //const auto& currentPosition = reactionStateContext.gameObject.GetWorldTransform().GetPosition();
        //LOG_DEBUG << reactionStateContext.navigationManager.GetNavigationProvider()->Dump(currentPath, currentPosition);
        return;
    }

    targetPosition = currentPath.back();

    LOG_DEBUG << "[" << reactionStateContext.gameObject.GetName() << "] Panic escape target: " << *targetPosition;
    auto onFailure = [&, goName = reactionStateContext.gameObject.GetName()]()
    {
        LOG_WARN << "[" << goName << "] Panic movement failed. Resending PanicEvent";
        reactionStateContext.controller.pushEventToQueue(PanicEvent{});
    };

    reactionStateContext.controller.pushEventToQueue(
        MoveToTarget{.target = *targetPosition, .moveType = AIMoveType::SPRINT, .onFailure = onFailure});
}
void PanicState::update(float)
{
    if (targetPosition)
    {
        const auto& currentPosition = reactionStateContext.gameObject.GetWorldTransform().GetPosition();
        auto distance               = glm::distance(currentPosition, *targetPosition);

        LOG_DEBUG << "[" << reactionStateContext.gameObject.GetName() << "] Distance to target: " << distance;
        if (distance < 1.0f)
        {
            LOG_DEBUG << "[" << reactionStateContext.gameObject.GetName() << "] Target reached. Sending ThreatCleared";
            reactionStateContext.controller.pushEventToQueue(ThreatCleared{});
        }
    }
}

void PanicState::update(const PanicEvent&)
{
    onEnter();
}
}  // namespace Components
}  // namespace GameEngine
