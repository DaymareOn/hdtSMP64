#pragma once

#include "DynamicHDT.h"
#include <hdtSerialization.h>

extern bool g_hasPapyrusExtension;

namespace hdt
{
	namespace Override
	{

		//The formID of the armoraddon in ArmorAttachEvent cannot be acquired, which makes it impossible to check override by the formID upon attaching armoraddon.
		class OverrideManager : public Serializer<void>
		{
		public:
			~OverrideManager() {};

			//Override virtual methods inherited from Serializer
			uint32_t FormatVersion() override { return 1; };

			uint32_t StorageName() override { return 'APFW'; };

			std::stringstream Serialize() override;

			/// Applies the state read from a side file on top of DynamicHDT's current state; the caller empties the
			/// current state first with clearState. Does nothing when DynamicHDT's script is not installed.
			void Deserialize(std::stringstream&) override;
			//Inherit End

			static OverrideManager* GetSingleton();

			/// True when DynamicHDT's script (Data/Scripts/DynamicHDT.pex) is installed, checked on each call: only then
			/// can scripts set DynamicHDT's state, and only then is it saved and loaded.
			bool isActive();

			/// Forgets all of DynamicHDT's state: a new game, or a game being loaded, starts from none and gets only what
			/// its own side file holds. Call it under the ActorManager mutex, like every change to that state.
			void clearState();

			std::string queryOverrideData();

			bool registerOverride(uint32_t actor_formID, std::string old_file_path, std::string new_file_path);

			std::string checkOverride(uint32_t actor_formID, std::string old_file_path);

		protected:
			OverrideManager() = default;
			std::unordered_map<uint32_t, std::unordered_map<std::string, std::string>> m_ActorPhysicsFileSwapList;
		};
	}
}
