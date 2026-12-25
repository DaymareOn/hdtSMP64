Scriptname DynamicHDT hidden

;PARAM:
;   new_physics_file_path   should be relative path which should look like the original xml path in nif file.
;   on_ARMA_item     should be referring to an ArmorAddon(ARMA) object for this to function.
;   persist          whether to remember the ArmorAddon object so as to avoid resetting physics file on loading save or re-equipping.
;
;Return:    true upon success
bool Function ReloadPhysicsFile(Actor on_actor, ArmorAddon on_ARMA_item, String new_physics_file_path, Bool persist, Bool verbose_log = false) native global

;PARAM:
;   new_physics_file_path   should be relative path which should look like the original xml path in nif file.
;   old_physics_file_path   original path of the physics file that's been written in the nif file.
;   persist          whether to remember old_physics_file_path.
;
;Return:    true upon success
bool Function SwapPhysicsFile(Actor on_actor, String old_physics_file_path, String new_physics_file_path, Bool persist, Bool verbose_log = false) native global

String Function QueryCurrentPhysicsFile(Actor on_actor, ArmorAddon on_ARMA_item, Bool verbose_log = false) native global

;PARAM:
;   actor       the actor whose physics bones to toggle.
;   boneNames   array of bone name strings (e.g. "NPC L Breast", "HDT Belly").
;   on          true = enable physics (dynamic), false = disable physics (kinematic/frozen).
;
;Return:    Bool array of same length as boneNames. Each entry is the previous state of that bone
;           (true = was dynamic, false = was kinematic or not found).
Bool[] Function TogglePhysics(Actor actor, String[] boneNames, Bool on) native global

;Pins where physics bones sit while they keep jiggling and turning.
;
;PARAM:
;   actor       the actor whose physics bones to lock.
;   boneNames   array of bone name strings (e.g. "NPC L Breast", "HDT Belly"): the names the bones carry in the
;               physics XML, after its rename map. Case does not matter. A bone that only the item's mesh brings
;               (a skirt or hair bone the skeleton lacks) is named as in the XML too, without the
;               "hdtSSEPhysics_AutoRename_..." prefix FSMP gives it in game; when two worn items bring a bone of
;               that name, both are locked. A name that is empty, longer than 256
;               bytes or holds a control character is refused (false, and a line in hdtsmp64.log).
;   lockX/lockY/lockZ   which world axes to lock. On a locked axis the bone's node (the point its mesh follows)
;                       stays where the skeleton puts it, which is where the bone would be without physics: it
;                       follows the actor as the actor walks and turns, but no physics push moves it along that
;                       axis. At the call the bone moves to that place within one frame. Free axes and rotation
;                       stay under physics, so unlike TogglePhysics the bone keeps simulating in place.
;                       All three false unlocks the bones.
;
;How long a lock lasts: from the call until a call with all three false unlocks it. It belongs to the actor and
;the bone name, not to the bone of the moment, so it survives armor changes, ResetPhysics, SwapPhysicsFile,
;ReloadPhysicsFile and the race menu, and it can be set before the item that carries the bone is equipped. A bone
;made kinematic with TogglePhysics keeps its lock and obeys it once made dynamic again. The lock is part of the
;saved game: saving keeps it, loading that save brings it back, a new game or an older save starts without it. It
;goes away when its actor is deleted.
;
;Limits: the bone follows the skeleton one frame late, like a bone without physics. When its parent bone is itself
;a physics bone, the place it is held at is the one that parent's physics gives. A bone that spins hard while a
;joint pulls on it can drift a little within a frame; the next frame corrects it. The locks are kept in the file
;Data/SKSE/Plugins/hdtOverrideSaves/<save name>.dhdt, with the SwapPhysicsFile overrides: a renamed or copied save
;loses them, and form IDs are stored as they are, so a load-order change can move a lock to another actor.
;
;Return:    Bool array of same length as boneNames. Each entry is whether the actor carries that bone now.
;           false = the bone is not there now; the lock is still kept for it, unless its name was refused.
Bool[] Function LockTranslation(Actor actor, String[] boneNames, Bool lockX, Bool lockY, Bool lockZ) native global

;PARAM:
;   actor   the actor to reset.
;   full    true = full reset: bones snap to reference pose, all velocity lost.
;           false = soft reset: physics systems rebuilt but current poses and velocities are kept.
;
Function ResetPhysics(Actor actor, Bool full) native global
