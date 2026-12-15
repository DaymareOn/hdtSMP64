#pragma once

#include <BulletDynamics/Dynamics/btRigidBody.h>

namespace hdt
{
	// @brief Holds a body in place and keeps the mass it had. The solver would otherwise let a kinematic body with mass take a
	// share of every correction and lose it.
	class PinnedBody
	{
	public:
		void pin(btRigidBody& body)
		{
			m_inverseMass = body.getInvMass();
			m_inverseInertia = body.getInvInertiaDiagLocal();
			const int flags = body.getCollisionFlags();
			body.setMassProps(0.0f, btVector3(0, 0, 0));
			body.updateInertiaTensor();
			// setMassProps marks the body static, which Bullet treats very differently.
			body.setCollisionFlags(flags | btCollisionObject::CF_KINEMATIC_OBJECT);
		}

		// @brief False when pin was not called, so there is no mass to give back.
		bool unpin(btRigidBody& body)
		{
			if (m_inverseMass <= 0.0f) {
				return false;
			}
			body.setMassProps(1.0f / m_inverseMass, btVector3(0, 0, 0));
			body.setInvInertiaDiagLocal(m_inverseInertia);
			body.updateInertiaTensor();
			body.setCollisionFlags(body.getCollisionFlags() & ~btCollisionObject::CF_KINEMATIC_OBJECT);
			m_inverseMass = 0.0f;
			return true;
		}

	private:
		float m_inverseMass = 0.0f;
		btVector3 m_inverseInertia{ 0, 0, 0 };
	};
}
