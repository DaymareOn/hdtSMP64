#pragma once

#include "PluginTypes.h"

#include <cstdint>

// Lets one grip layer, such as a VR hand mod, take hold of the hair and armor strands hdtSMP64 simulates, and of the bones of
// plugin systems built with kGripBones. hdtSMP64 reports where strands are and holds points of them where the caller says;
// picking, hand tracking and any VR input stay with the caller.
// Every call is made on the main thread, from a PluginFrameEvent listener, and blocks until a running step finishes.
namespace hdt
{
	enum class StrandKind : std::uint8_t
	{
		Armor,
		HeadPart,
		Wig,    // worn armor with a hair-tinted shape
		Plugin  // a plugin system; expect new values after this one
	};

	// A stretch of strand: the part between a bone and the bone above it. A plugin system's bone with no pinned bone above it
	// is a point: start, end and root are the bone and the rest lengths are 0.
	struct StrandSegment
	{
		std::uint32_t size = sizeof(StrandSegment);
		std::uint64_t system = 0;
		std::uint32_t generation = 0;  // reserved; a rebuilt system gets a new id, so a stale id is refused
		std::uint32_t bone = 0;        // the bone at the end of the segment
		std::uint32_t strand = 0;      // equal for every segment of one chain below a pinned bone, stable until the system goes or its bones are pinned or freed
		StrandKind kind = StrandKind::Armor;
		Vec3 start;  // live world positions
		Vec3 end;
		// Length of the node chain at rest from the root to each end, game units. start and end are body origins, so
		// their distance at rest can differ from it when a bone's mass is off its node.
		float restLengthStart = 0.0f;
		float restLengthEnd = 0.0f;
		Vec3 root;                // live world position of the pinned bone the chain hangs from
		std::uint32_t owner = 0;  // FormID of the actor wearing it or of the plugin system's reference, or 0 when unknown
	};

	// Where a hold wants a point of a bone and how hard it pulls. The pull follows the target's motion, one frame behind
	// it. One hold per system, bone and hand.
	struct StrandHold
	{
		std::uint32_t size = sizeof(StrandHold);
		std::uint64_t system = 0;
		std::uint32_t generation = 0;
		std::uint32_t bone = 0;
		std::uint8_t hand = 0;   // 0 left, 1 right
		Vec3 local;              // held point in the frame of the bone's body, whose origin is StrandSegment::end
		Vec3 target;             // where the hand wants it, world space
		float stiffness = 0.0f;  // acceleration per unit of distance, 1/s^2, the same for every mass; 0 uses the default, meant for a hand
		float maxPull = 0.0f;    // largest acceleration, game units/s^2; 0 uses the default, meant for a hand
	};

	// Filled by hdtSMP64 up to the size the caller sets.
	struct StrandHoldState
	{
		std::uint32_t size = sizeof(StrandHoldState);
		std::uint32_t handle = 0;  // 0: refused or no longer held
		float tension = 0.0f;      // distance of the held point from its target, game units, as the last step left it
		float pulled = 0.0f;       // share of maxPull in use, 0 to 1
		bool slipped = false;      // the pull is at its limit, or the point is far from its target
		Vec3 heldWorld;            // where the held point is now
	};

	class IGripService
	{
	public:
		// @brief Writes the strand segments of hdtSMP64-simulated hair, armor and kGripBones plugin systems that lie within radius of
		// center, nearest first, and returns how many there are; at most capacity are written. out is stepped by out[0].size, so a
		// caller built against another version of StrandSegment stays safe. Systems a mesh owner claimed are not listed.
		virtual std::uint32_t queryStrands(const Vec3& center, float radius, StrandSegment* out, std::uint32_t capacity) = 0;
		// @brief Starts or moves a hold; at most 12 per hand. False, with handle 0, when refused (stale system, a bone that is not
		// simulated, hand full).
		virtual bool beginHold(const StrandHold& hold, StrandHoldState& state) = 0;
		// @brief Moves a hold's target; call every frame. A hold not updated for 3 stepped frames is released. False, with handle
		// 0, once the hold is released or dead.
		virtual bool updateHold(std::uint32_t handle, const Vec3& target, StrandHoldState& state) = 0;
		virtual void endHold(std::uint32_t handle) = 0;
		// @brief False, with handle 0, once the hold is released or dead.
		virtual bool getHoldState(std::uint32_t handle, StrandHoldState& state) = 0;
		// @brief Releases every hold. hdtSMP64 does it too on a world reset, and for the holds of a system that is rebuilt or removed.
		virtual void endAllHolds() = 0;
	};
}
