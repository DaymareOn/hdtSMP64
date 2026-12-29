#pragma once

#include "PluginGripAPI.h"
#include "hdtSkinnedMesh/hdtSkinnedMeshSystem.h"

#include <array>
#include <vector>

namespace hdt
{
	class GripService final : public IGripService
	{
	public:
		static GripService& instance();

		std::uint32_t queryStrands(const Vec3& center, float radius, StrandSegment* out, std::uint32_t capacity) override;
		bool beginHold(const StrandHold& hold, StrandHoldState& state) override;
		bool updateHold(std::uint32_t handle, const Vec3& target, StrandHoldState& state) override;
		void endHold(std::uint32_t handle) override;
		bool getHoldState(std::uint32_t handle, StrandHoldState& state) override;
		void endAllHolds() override;
		void clear();
		void releaseSystem(std::uint64_t system);

		// @brief Finds the held bodies and releases dead holds; call before the frame's first step.
		// @param simulatedTime The time the frame's steps add up to, more than 0.
		// @param offset What the bodies were moved back by for the step (applyTranslationOffset).
		void beginFrame(float simulatedTime, const btVector3& offset, const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems);
		void pull(float timeStep);
		// @brief Records where the frame left each hold; call once the bodies are back in world space.
		void endFrame();

	private:
		static constexpr std::uint32_t kHandsMax = 2;
		static constexpr std::uint32_t kHoldsPerHand = 12;
		static constexpr std::uint32_t kSlots = kHandsMax * kHoldsPerHand;

		struct Hold
		{
			bool used = false;
			std::uint32_t serial = 0;
			StrandHold request;
			std::uint32_t missedSteps = 0;
			btRigidBody* body = nullptr;  // valid between beginFrame and endFrame only
			btVector3 target{ 0, 0, 0 };  // where the last step left the moving target, world space
			btVector3 targetVelocity{ 0, 0, 0 };
			bool limited = false;
			StrandHoldState state;
		};
		std::array<Hold, kSlots> m_holds;
		std::uint32_t m_serial = 0;
		btVector3 m_offset{ 0, 0, 0 };

		Hold* find(std::uint32_t handle);
	};
}
