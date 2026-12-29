#pragma once

#include "PluginGripAPI.h"
#include "PluginOwnerAPI.h"
#include "PluginSystemAPI.h"

/*Plugins should register for messages from hdtSMP64 via SKSE during SKSE's PostLoad event.
* When ready, hdtSMP64 will send a message of type MSG_STARTUP containing a PluginInterface* as data.
*
* Plugin authors need both this header and PluginOwnerAPI.h.
*
* A plugin MUST verify compatibility with the interface version before calling any other functions.
* The interface version is semantic, meaning that
*	- any incompatible API change increments the MAJOR version
*	- any backwards-compatible new feature increments the MINOR version
*	- a PATCH update does not change anything in this API
*
* A plugin MUST verify compatibility with the Bullet version if it intends to interact with any Bullet object.
* Refer to Bullet documentation for information about their versioning scheme.
*
* If compatible, the plugin may call other functions on the PluginInterface at any time.
* The PluginInterface pointer shall remain valid until shutdown.
*/

template <typename T>
class btAlignedObjectArray;
class btCollisionObject;

namespace hdt
{
	//Sent right before the physics simulation begins updating.
	//Only forces and torques may be applied during this event.
	//The collision objects must in every other regard be treated as read-only.
	struct PreStepEvent
	{
		const btAlignedObjectArray<btCollisionObject*>& objects;
		float timeStep{ 0.0f };
	};

	//Sent right after the physics simulation has finished updating.
	//The collision objects must in every regard be treated as read-only.
	struct PostStepEvent
	{
		const btAlignedObjectArray<btCollisionObject*>& objects;
		float timeStep{ 0.0f };
	};

	using IPreStepListener = RE::BSTEventSink<PreStepEvent>;
	using IPostStepListener = RE::BSTEventSink<PostStepEvent>;

	// Sent on the main thread after hdtSMP64's own frame handler, outside its simulation lock.
	struct PluginFrameEvent
	{
		// True when hdtSMP64 suspends its simulation: engine pause, a pausing menu, or loading.
		bool gamePaused{ false };
		// The interval hdtSMP64 simulated this frame; 0 when it did not step.
		float timeStep{ 0.0f };
	};

	// Sent on the main thread after hdtSMP64 has joined its simulation and written its bone transforms, before skinning.
	struct PluginFrameSyncEvent
	{
	};

	// Sent once on the main thread at game quit, before mesh claims are released. Frame events stop after it.
	struct PluginShutdownEvent
	{
	};

	// Sent on the main thread under hdtSMP64's simulation lock, after the simulation has been joined and before
	// hdtSMP64 writes its bone transforms to the scene nodes. It fires only in frames where hdtSMP64 writes new
	// transforms; PluginFrameEvent of the same frame always comes first. This is where a plugin may change its systems
	// (pinBone, setBodyState, applyCentralImpulse and the other mutating IPluginSystem calls) and have the result reach
	// this frame's nodes. PluginFrameSyncEvent follows it after the write.
	struct PluginBeforeWriteEvent
	{
	};

	using IFrameListener = RE::BSTEventSink<PluginFrameEvent>;
	using IBeforeWriteListener = RE::BSTEventSink<PluginBeforeWriteEvent>;
	using IFrameSyncListener = RE::BSTEventSink<PluginFrameSyncEvent>;
	using IShutdownListener = RE::BSTEventSink<PluginShutdownEvent>;

	struct CapsuleColliderDesc
	{
		// Set to sizeof(CapsuleColliderDesc). A smaller size from an older header is accepted.
		std::uint32_t size{ sizeof(CapsuleColliderDesc) };
		// The collider follows this node's world transform, scale included. The collider keeps it alive until removed.
		RE::NiAVObject* node{ nullptr };
		// Segment endpoints in the node's local space, in game units before the node's scale.
		Vec3 a;
		Vec3 b;
		// Radius in game units before the node's scale.
		float radius{ 0.0f };
		// Also test the positions the capsule passed through since the last frame (up to 64), so a fast weapon cannot skip a bone.
		bool sweep{ false };
	};

	class PluginInterface
	{
	public:
		enum MessageType : unsigned long
		{
			MSG_STARTUP,
		};

		struct Version
		{
			int major;
			int minor;
			int patch;
		};

		struct VersionInfo
		{
			Version interfaceVersion;
			Version bulletVersion;
		};

	public:
		constexpr static Version INTERFACE_VERSION{ 2, 3, 0 };
		constexpr static Version BULLET_VERSION{ 3, 24, 0 };

	public:
		virtual ~PluginInterface() = default;

		virtual const VersionInfo& getVersionInfo() const = 0;

		virtual void addListener(IPreStepListener*) = 0;
		virtual void removeListener(IPreStepListener*) = 0;

		virtual void addListener(IPostStepListener*) = 0;
		virtual void removeListener(IPostStepListener*) = 0;

		// @brief Registers a mesh owner. Ignores null and already registered owners.
		virtual void addMeshOwner(IMeshOwner*, const MeshOwnerInfo&) = 0;

		// @brief Unregisters an owner. Call it from the game main thread, not from inside claim or release. It returns
		// after any running claim or release has finished; hdtSMP64 then never calls the owner or its claims again, so the
		// owner frees its remaining per-mesh state itself. The affected actors are rebuilt on the main thread.
		virtual void removeMeshOwner(IMeshOwner*) = 0;

		// @brief Rebuilds an actor's meshes: each releases its claim and asks the owners again. This is how an owner
		// gives a mesh back (decline in claim, then call this). Main thread only, not from inside claim or release; the
		// rebuild is queued, so release runs later.
		virtual void reloadActorPhysics(RE::Actor*) = 0;

		// @brief Registers a listener for PluginFrameEvent. Listeners run in registration order, on the main thread,
		// after hdtSMP64's own handlers. A listener may add or remove listeners; additions take effect from the next
		// event. A listener must stay valid until its removal returns. Adding or removing from another thread blocks
		// until the current event ends. Do not call removeMeshOwner from a listener.
		virtual void addFrameListener(IFrameListener*) = 0;
		virtual void removeFrameListener(IFrameListener*) = 0;

		// @brief Registers a listener for PluginFrameSyncEvent. Same contract as addFrameListener.
		virtual void addFrameSyncListener(IFrameSyncListener*) = 0;
		virtual void removeFrameSyncListener(IFrameSyncListener*) = 0;

		// @brief Registers a listener for PluginShutdownEvent. Same contract as addFrameListener.
		virtual void addShutdownListener(IShutdownListener*) = 0;
		virtual void removeShutdownListener(IShutdownListener*) = 0;

		// @brief Declares whether the caller drives the player's visible body with the camera (a first-person body mod).
		// While set, hdtSMP64 simulates the player in body-local space: whole-body motion injects no velocity; gravity and
		// animation-relative motion still apply. One switch for all plugins: the last call wins. Main thread, any time
		// after MSG_STARTUP.
		virtual void setPlayerBodyCameraDriven(bool) = 0;

		// @brief Whether the player's body is declared camera-driven. A mesh owner simulating the player's meshes reads
		// this to apply the same body-local treatment. Any thread.
		virtual bool isPlayerBodyCameraDriven() const = 0;

		// ---- 2.3.0 ----

		// @brief The service a grip layer uses to find and hold strands of hair, armor and kGripBones plugin systems. Valid until
		// shutdown.
		virtual IGripService* getGripService() = 0;

		// @brief True while a loading screen suspends hdtSMP64's simulation.
		virtual bool isLoading() const = 0;

		// @brief Registers a listener for PluginBeforeWriteEvent. Same contract as addFrameListener.
		virtual void addBeforeWriteListener(IBeforeWriteListener*) = 0;
		virtual void removeBeforeWriteListener(IBeforeWriteListener*) = 0;

		// @brief Builds a physics system for a prop's node tree and adds it to the world. Main thread, from a
		// PluginFrameEvent listener. Returns null on failure, including when 256 plugin systems already exist; create a
		// system only while its prop is near, and destroy it when it is not. The caller owns the handle until IPluginSystem::destroy.
		virtual IPluginSystem* createSystem(RE::NiNode* root, const SystemOptions& options) = 0;

		// @brief Revision of the XML features this build understands: 1 adds <limit-mode> and <solver-iterations> on a
		// stiffspring-constraint; 2 adds <angular-factor> and <wind-twist> on a bone; 3
		// adds <limit-mode>hard</limit-mode>; 4 adds <world-contact> and <world-contact-margin> on a bone. An older build
		// skips unknown XML tags with a warning, so a plugin whose assets need a tag compares this with the revision it
		// requires and refuses to start, instead of running with the tag ignored.
		virtual std::uint32_t getXmlSchemaVersion() const = 0;

		// @brief Attaches a capsule to a scene node. Free bones of plugin systems are pushed out of it each frame, and
		// take the speed of the capsule where it moves into them. Bones of actor armor and hair are not affected. Hard
		// spring limits and world contact act after capsules and win over them. Main thread, from a PluginFrameEvent
		// listener; blocks until a running step finishes. Returns a handle, or 0 for a null node, a non-finite or
		// non-positive size, or when 64 capsules already exist.
		virtual std::uint32_t addCapsuleCollider(const CapsuleColliderDesc& desc) = 0;
		// @brief Changes the capsule's node-local endpoints and radius. Same context as addCapsuleCollider. An unknown
		// handle does nothing.
		virtual void setCapsuleCollider(std::uint32_t handle, const Vec3& a, const Vec3& b, float radius) = 0;
		// @brief Removes the capsule and releases its node. Same context as addCapsuleCollider. An unknown handle does
		// nothing. Capsules left at shutdown are removed by hdtSMP64.
		virtual void removeCapsuleCollider(std::uint32_t handle) = 0;
	};
}
