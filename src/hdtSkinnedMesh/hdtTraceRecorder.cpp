#include "hdtTraceRecorder.h"
#include "hdtConeTwistConstraint.h"
#include "hdtGeneric6DofConstraint.h"
#include "hdtSkinnedMeshBone.h"
#include "hdtStiffSpringConstraint.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <rapidjson/document.h>
#include <rapidjson/istreamwrapper.h>
#include <rapidjson/prettywriter.h>
#include <rapidjson/stringbuffer.h>

namespace hdt
{
	namespace
	{
		const std::filesystem::path kTraceDirectory = "Data/SKSE/Plugins/hdtSMP64/trace";
		const std::filesystem::path kRequestFile = kTraceDirectory / "request.json";
		constexpr uint32_t kPollInterval = 30;
		constexpr uint32_t kFormatVersion = 1;
		constexpr uint32_t kMaxTraceMinutes = 10;
		constexpr uint32_t kStepsPerSecond = 60;
		constexpr uint32_t kMaxSteps = kMaxTraceMinutes * 60 * kStepsPerSecond;
		constexpr uint64_t kMaxTraceBytes = 2ull << 30;
		constexpr uint32_t kPreFloatsPerBody = 26;
		constexpr uint32_t kPostFloatsPerBody = 13;
		constexpr uint32_t kStepHeaderBytes = 4 + 4 + 12 + 4;
		constexpr uint32_t kStepFlagWind = 1;
		constexpr uint32_t kContactFloats = 18;
		constexpr uint32_t kMeshVertexFloats = 4;
		constexpr uint32_t kMeshFlagDisabled = 1;
		constexpr uint32_t kStepFlagState = 2;

		/// Writes a NaN or infinite number as null; rapidjson's own Double writes nothing after the key, which breaks the JSON.
		class Writer : public rapidjson::PrettyWriter<rapidjson::StringBuffer>
		{
		public:
			using Base = rapidjson::PrettyWriter<rapidjson::StringBuffer>;
			using Base::Base;

			bool Double(double a_value) { return std::isfinite(a_value) ? Base::Double(a_value) : Base::Null(); }
		};

		void writeVector(Writer& a_writer, const btVector3& a_value)
		{
			a_writer.StartArray();
			a_writer.Double(a_value.x());
			a_writer.Double(a_value.y());
			a_writer.Double(a_value.z());
			a_writer.EndArray();
		}

		void writeTransform(Writer& a_writer, const btTransform& a_value)
		{
			btQuaternion rotation;
			a_value.getBasis().getRotation(rotation);
			a_writer.StartObject();
			a_writer.Key("origin");
			writeVector(a_writer, a_value.getOrigin());
			a_writer.Key("rotation");
			a_writer.StartArray();
			a_writer.Double(rotation.x());
			a_writer.Double(rotation.y());
			a_writer.Double(rotation.z());
			a_writer.Double(rotation.w());
			a_writer.EndArray();
			a_writer.EndObject();
		}

		void writeBody(Writer& a_writer, const SkinnedMeshBone& a_bone, bool a_boundary)
		{
			const btRigidBody& body = a_bone.m_rig;
			const bool kinematic = body.isStaticOrKinematicObject();
			a_writer.StartObject();
			a_writer.Key("name");
			a_writer.String(a_bone.m_name.c_str());
			a_writer.Key("kinematic");
			a_writer.Bool(kinematic);
			a_writer.Key("boundary");
			a_writer.Bool(a_boundary);
			a_writer.Key("inverseMass");
			a_writer.Double(body.getInvMass());
			a_writer.Key("inverseInertiaLocal");
			writeVector(a_writer, body.getInvInertiaDiagLocal());
			a_writer.Key("linearDamping");
			a_writer.Double(body.getLinearDamping());
			a_writer.Key("angularDamping");
			a_writer.Double(body.getAngularDamping());
			if (!kinematic) {
				a_writer.Key("gravity");
				writeVector(a_writer, (body.getFlags() & BT_DISABLE_WORLD_GRAVITY) ? btVector3(0, 0, 0) : body.getGravity());
			}
			a_writer.EndObject();
		}

		void writeRotationalMotor(Writer& a_writer, const btRotationalLimitMotor2& a_motor)
		{
			a_writer.StartObject();
			a_writer.Key("lower");
			a_writer.Double(a_motor.m_loLimit);
			a_writer.Key("upper");
			a_writer.Double(a_motor.m_hiLimit);
			a_writer.Key("bounce");
			a_writer.Double(a_motor.m_bounce);
			a_writer.Key("stopERP");
			a_writer.Double(a_motor.m_stopERP);
			a_writer.Key("stopCFM");
			a_writer.Double(a_motor.m_stopCFM);
			a_writer.Key("springEnabled");
			a_writer.Bool(a_motor.m_enableSpring);
			a_writer.Key("springStiffness");
			a_writer.Double(a_motor.m_springStiffness);
			a_writer.Key("springStiffnessLimited");
			a_writer.Bool(a_motor.m_springStiffnessLimited);
			a_writer.Key("springDamping");
			a_writer.Double(a_motor.m_springDamping);
			a_writer.Key("springDampingLimited");
			a_writer.Bool(a_motor.m_springDampingLimited);
			a_writer.Key("equilibrium");
			a_writer.Double(a_motor.m_equilibriumPoint);
			a_writer.Key("nonHookeanStiffness");
			a_writer.Double(a_motor.m_nonHookeanStiffness);
			a_writer.Key("nonHookeanDamping");
			a_writer.Double(a_motor.m_nonHookeanDamping);
			a_writer.Key("motorEnabled");
			a_writer.Bool(a_motor.m_enableMotor);
			a_writer.Key("servoEnabled");
			a_writer.Bool(a_motor.m_servoMotor);
			a_writer.Key("servoTarget");
			a_writer.Double(a_motor.m_servoTarget);
			a_writer.Key("targetVelocity");
			a_writer.Double(a_motor.m_targetVelocity);
			a_writer.Key("maxMotorForce");
			a_writer.Double(a_motor.m_maxMotorForce);
			a_writer.EndObject();
		}

		void writeFlags(Writer& a_writer, const bool (&a_flags)[3])
		{
			a_writer.StartArray();
			for (const bool flag : a_flags)
				a_writer.Bool(flag);
			a_writer.EndArray();
		}

		void writeGeneric6Dof(Writer& a_writer, Generic6DofConstraint& a_constraint)
		{
			a_writer.Key("type");
			a_writer.String("generic6dofSpring2");
			a_writer.Key("frameA");
			writeTransform(a_writer, a_constraint.getFrameOffsetA());
			a_writer.Key("frameB");
			writeTransform(a_writer, a_constraint.getFrameOffsetB());
			a_writer.Key("rotationOrder");
			a_writer.Int(static_cast<int>(a_constraint.getRotationOrder()));

			btTranslationalLimitMotor2* linear = a_constraint.getTranslationalLimitMotor();
			a_writer.Key("linear");
			a_writer.StartObject();
			a_writer.Key("lower");
			writeVector(a_writer, linear->m_lowerLimit);
			a_writer.Key("upper");
			writeVector(a_writer, linear->m_upperLimit);
			a_writer.Key("stopERP");
			writeVector(a_writer, linear->m_stopERP);
			a_writer.Key("stopCFM");
			writeVector(a_writer, linear->m_stopCFM);
			a_writer.Key("springEnabled");
			writeFlags(a_writer, linear->m_enableSpring);
			a_writer.Key("springStiffness");
			writeVector(a_writer, linear->m_springStiffness);
			a_writer.Key("springStiffnessLimited");
			writeFlags(a_writer, linear->m_springStiffnessLimited);
			a_writer.Key("springDamping");
			writeVector(a_writer, linear->m_springDamping);
			a_writer.Key("springDampingLimited");
			writeFlags(a_writer, linear->m_springDampingLimited);
			a_writer.Key("equilibrium");
			writeVector(a_writer, linear->m_equilibriumPoint);
			a_writer.Key("nonHookeanStiffness");
			writeVector(a_writer, linear->m_nonHookeanStiffness);
			a_writer.Key("nonHookeanDamping");
			writeVector(a_writer, linear->m_nonHookeanDamping);
			a_writer.Key("motorEnabled");
			writeFlags(a_writer, linear->m_enableMotor);
			a_writer.Key("servoEnabled");
			writeFlags(a_writer, linear->m_servoMotor);
			a_writer.Key("servoTarget");
			writeVector(a_writer, linear->m_servoTarget);
			a_writer.Key("targetVelocity");
			writeVector(a_writer, linear->m_targetVelocity);
			a_writer.Key("maxMotorForce");
			writeVector(a_writer, linear->m_maxMotorForce);
			a_writer.EndObject();

			a_writer.Key("angular");
			a_writer.StartArray();
			for (int axis = 0; axis < 3; ++axis)
				writeRotationalMotor(a_writer, *a_constraint.getRotationalLimitMotor(axis));
			a_writer.EndArray();
		}

		void writeConeTwist(Writer& a_writer, ConeTwistConstraint& a_constraint)
		{
			a_writer.Key("type");
			a_writer.String("coneTwist");
			a_writer.Key("frameA");
			writeTransform(a_writer, a_constraint.getFrameOffsetA());
			a_writer.Key("frameB");
			writeTransform(a_writer, a_constraint.getFrameOffsetB());
			a_writer.Key("swingSpan1");
			a_writer.Double(a_constraint.getSwingSpan1());
			a_writer.Key("swingSpan2");
			a_writer.Double(a_constraint.getSwingSpan2());
			a_writer.Key("twistSpan");
			a_writer.Double(a_constraint.getTwistSpan());
			a_writer.Key("limitSoftness");
			a_writer.Double(a_constraint.getLimitSoftness());
			a_writer.Key("biasFactor");
			a_writer.Double(a_constraint.getBiasFactor());
			a_writer.Key("relaxationFactor");
			a_writer.Double(a_constraint.getRelaxationFactor());
			a_writer.Key("damping");
			a_writer.Double(a_constraint.getDamping());
		}

		void writeStiffSpring(Writer& a_writer, const StiffSpringConstraint& a_constraint, bool a_history)
		{
			a_writer.Key("type");
			a_writer.String("stiffSpring");
			a_writer.Key("minDistance");
			a_writer.Double(a_constraint.m_minDistance);
			a_writer.Key("maxDistance");
			a_writer.Double(a_constraint.m_maxDistance);
			a_writer.Key("stiffness");
			a_writer.Double(a_constraint.m_stiffness);
			a_writer.Key("damping");
			a_writer.Double(a_constraint.m_damping);
			a_writer.Key("equilibrium");
			a_writer.Double(a_constraint.m_equilibriumPoint);
			a_writer.Key("correctiveLimit");
			a_writer.Bool(a_constraint.m_correctiveLimit);
			a_writer.Key("hardLimit");
			a_writer.Bool(a_constraint.m_hardLimit);
			a_writer.Key("solverIterations");
			a_writer.Int(a_constraint.getOverrideNumSolverIterations());
			if (a_history) {
				a_writer.Key("oldDiff");
				a_writer.Double(a_constraint.oldDiff());
			}
			a_writer.Key("rigToLocalA");
			writeTransform(a_writer, a_constraint.m_boneA->m_rigToLocal);
			a_writer.Key("rigToLocalB");
			writeTransform(a_writer, a_constraint.m_boneB->m_rigToLocal);
		}

		void writeSolverInfo(Writer& a_writer, const btContactSolverInfo& a_info)
		{
			a_writer.StartObject();
			a_writer.Key("iterations");
			a_writer.Int(a_info.m_numIterations);
			a_writer.Key("tau");
			a_writer.Double(a_info.m_tau);
			a_writer.Key("damping");
			a_writer.Double(a_info.m_damping);
			a_writer.Key("friction");
			a_writer.Double(a_info.m_friction);
			a_writer.Key("restitution");
			a_writer.Double(a_info.m_restitution);
			a_writer.Key("erp");
			a_writer.Double(a_info.m_erp);
			a_writer.Key("erp2");
			a_writer.Double(a_info.m_erp2);
			a_writer.Key("globalCfm");
			a_writer.Double(a_info.m_globalCfm);
			a_writer.Key("warmstartingFactor");
			a_writer.Double(a_info.m_warmstartingFactor);
			a_writer.Key("linearSlop");
			a_writer.Double(a_info.m_linearSlop);
			a_writer.Key("maxErrorReduction");
			a_writer.Double(a_info.m_maxErrorReduction);
			a_writer.Key("sor");
			a_writer.Double(a_info.m_sor);
			a_writer.Key("splitImpulse");
			a_writer.Bool(a_info.m_splitImpulse);
			a_writer.Key("splitImpulseTurnErp");
			a_writer.Double(a_info.m_splitImpulseTurnErp);
			a_writer.Key("solverMode");
			a_writer.Int(a_info.m_solverMode);
			a_writer.EndObject();
		}

		std::string sanitizedName(const std::string& a_name)
		{
			std::string result;
			for (const char c : a_name) {
				if (std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-')
					result.push_back(c);
			}
			return result.empty() ? std::string("trace") : result;
		}

		bool isRequestName(const std::string& a_name)
		{
			const std::string request = kRequestFile.stem().string();
			return std::equal(a_name.begin(), a_name.end(), request.begin(), request.end(), [](char a_left, char a_right) {
				return std::tolower(static_cast<unsigned char>(a_left)) == std::tolower(static_cast<unsigned char>(a_right));
			});
		}

		void writeFloats(std::ofstream& a_out, const float* a_values, size_t a_count)
		{
			a_out.write(reinterpret_cast<const char*>(a_values), static_cast<std::streamsize>(a_count * sizeof(float)));
		}

		uint64_t stepRecordBytes(size_t a_bodyCount, size_t a_meshCount, uint64_t a_meshVertexCount)
		{
			return kStepHeaderBytes + a_bodyCount * (kPreFloatsPerBody + kPostFloatsPerBody) * sizeof(float) + sizeof(uint32_t) +
			       a_meshCount * sizeof(uint32_t) + a_meshVertexCount * kMeshVertexFloats * sizeof(float);
		}

		void writeStrings(Writer& a_writer, const std::vector<std::string>& a_values)
		{
			a_writer.StartArray();
			for (const std::string& value : a_values)
				a_writer.String(value.c_str());
			a_writer.EndArray();
		}

		void writeIndices(Writer& a_writer, const std::vector<uint32_t>& a_values)
		{
			a_writer.StartArray();
			for (uint32_t value : a_values)
				a_writer.Uint(value);
			a_writer.EndArray();
		}

		void writeFloats(Writer& a_writer, const std::vector<float>& a_values)
		{
			a_writer.StartArray();
			for (float value : a_values)
				a_writer.Double(value);
			a_writer.EndArray();
		}

		void writeBoneRef(Writer& a_writer, const TraceMesh::BoneRef& a_bone)
		{
			a_writer.Key("name");
			a_writer.String(a_bone.name.c_str());
			a_writer.Key("body");
			a_writer.Int(a_bone.body);
		}

		void writeBoneRefs(Writer& a_writer, const std::vector<TraceMesh::BoneRef>& a_bones)
		{
			a_writer.StartArray();
			for (const TraceMesh::BoneRef& bone : a_bones) {
				a_writer.StartObject();
				writeBoneRef(a_writer, bone);
				a_writer.EndObject();
			}
			a_writer.EndArray();
		}

		void writeMesh(Writer& a_writer, const TraceMesh& a_mesh)
		{
			a_writer.StartObject();
			a_writer.Key("name");
			a_writer.String(a_mesh.name.c_str());
			a_writer.Key("system");
			a_writer.Uint(a_mesh.systemIndex);
			a_writer.Key("shared");
			a_writer.String(a_mesh.shared.c_str());
			a_writer.Key("shape");
			a_writer.String(a_mesh.perTriangle ? "per-triangle" : "per-vertex");
			a_writer.Key("margin");
			a_writer.Double(a_mesh.margin);
			if (a_mesh.perTriangle) {
				a_writer.Key("penetration");
				a_writer.Double(a_mesh.penetration);
				a_writer.Key("vertexMargin");
				a_writer.Double(a_mesh.vertexMargin);
			}
			a_writer.Key("tags");
			writeStrings(a_writer, a_mesh.tags);
			a_writer.Key("canCollideWithTags");
			writeStrings(a_writer, a_mesh.canCollideWithTags);
			a_writer.Key("noCollideWithTags");
			writeStrings(a_writer, a_mesh.noCollideWithTags);
			a_writer.Key("canCollideWithBones");
			writeBoneRefs(a_writer, a_mesh.canCollideWithBones);
			a_writer.Key("noCollideWithBones");
			writeBoneRefs(a_writer, a_mesh.noCollideWithBones);
			a_writer.Key("vertexCount");
			a_writer.Uint(a_mesh.vertexCount);
			a_writer.Key("triangles");
			writeIndices(a_writer, a_mesh.triangles);
			a_writer.Key("vertices");
			writeIndices(a_writer, a_mesh.vertices);
			a_writer.Key("skinBones");
			a_writer.StartArray();
			for (const TraceMesh::SkinBone& bone : a_mesh.skinBones) {
				a_writer.StartObject();
				writeBoneRef(a_writer, bone);
				a_writer.Key("weightThreshold");
				a_writer.Double(bone.weightThreshold);
				a_writer.Key("kinematic");
				a_writer.Bool(bone.kinematic);
				a_writer.EndObject();
			}
			a_writer.EndArray();
			a_writer.Key("vertexBones");
			writeIndices(a_writer, a_mesh.vertexBones);
			a_writer.Key("vertexWeights");
			writeFloats(a_writer, a_mesh.vertexWeights);
			a_writer.Key("vertexFlexible");
			writeFloats(a_writer, a_mesh.vertexFlexible);
			a_writer.Key("triangleGroups");
			writeIndices(a_writer, a_mesh.triangleGroups);
			a_writer.Key("vertexGroups");
			writeIndices(a_writer, a_mesh.vertexGroups);
			a_writer.EndObject();
		}

		std::string describeSolver(const btContactSolverInfo& a_info)
		{
			rapidjson::StringBuffer buffer;
			Writer writer(buffer);
			writeSolverInfo(writer, a_info);
			return buffer.GetString();
		}

		/// Writes `a_key: [{index, value}]` for each entry whose description differs from a_state, updates a_state and
		/// returns whether anything differed.
		template <class Describe>
		bool writeChanged(Writer& a_writer, const char* a_key, std::vector<std::string>& a_state, Describe a_describe)
		{
			bool open = false;
			for (size_t i = 0; i < a_state.size(); ++i) {
				std::string description = a_describe(i);
				if (description == a_state[i])
					continue;
				if (!open) {
					a_writer.Key(a_key);
					a_writer.StartArray();
					open = true;
				}
				a_writer.StartObject();
				a_writer.Key("index");
				a_writer.Uint(static_cast<unsigned>(i));
				a_writer.Key("value");
				a_writer.RawValue(description.c_str(), description.size(), rapidjson::kObjectType);
				a_writer.EndObject();
				a_state[i] = std::move(description);
			}
			if (open)
				a_writer.EndArray();
			return open;
		}
	}

	bool TraceRecorder::pollRequest(TraceRequest& a_request)
	{
		if (++m_pollCounter < kPollInterval)
			return false;
		m_pollCounter = 0;

		std::error_code error;
		if (!std::filesystem::exists(kRequestFile, error))
			return false;

		std::ifstream stream(kRequestFile);
		rapidjson::IStreamWrapper wrapper(stream);
		rapidjson::Document document;
		document.ParseStream(wrapper);
		stream.close();
		if (document.HasParseError() || !document.IsObject()) {
			// A running trace leaves it alone: it may be a request still being written.
			if (!m_active) {
				std::filesystem::remove(kRequestFile, error);
				logger::warn("[Trace] Ignoring unreadable trace request");
			}
			return false;
		}

		const bool hasSteps = document.HasMember("steps") && document["steps"].IsUint();
		const bool stop = (document.HasMember("stop") && document["stop"].IsBool() && document["stop"].GetBool()) || (hasSteps && document["steps"].GetUint() == 0);
		if (m_active && !stop)
			return false;
		if (!std::filesystem::remove(kRequestFile, error) && !stop) {
			logger::warn("[Trace] Ignoring a trace request that cannot be removed, so it would start again: {}", error.message());
			return false;
		}

		a_request = {};
		a_request.stop = stop;
		if (stop)
			return true;

		a_request.name = document.HasMember("name") && document["name"].IsString() ? sanitizedName(document["name"].GetString()) : "trace";
		if (document.HasMember("filter") && document["filter"].IsString())
			a_request.filter = document["filter"].GetString();
		if (!hasSteps) {
			logger::warn("[Trace] Ignoring trace request '{}': 'steps' is missing or not a positive integer", a_request.name);
			return false;
		}
		a_request.steps = document["steps"].GetUint();
		if (a_request.steps > kMaxSteps) {
			logger::warn("[Trace] Trace request '{}' asks for {} steps; recording {}", a_request.name, a_request.steps, kMaxSteps);
			a_request.steps = kMaxSteps;
		}
		return true;
	}

	void TraceRecorder::setWorldState(bool a_windEnabled, const btVector3& a_windSpeed, float a_windTime)
	{
		m_windEnabled = a_windEnabled;
		m_windSpeed = a_windSpeed;
		m_windTime = a_windTime;
	}

	bool TraceRecorder::begin(const TraceRequest& a_request, std::vector<RE::BSTSmartPointer<SkinnedMeshBone>> a_bodies, const btAlignedObjectArray<btTypedConstraint*>& a_constraints, const btContactSolverInfo& a_solverInfo, const btVector3& a_gravity, std::vector<TraceMesh> a_meshes)
	{
		reset();
		m_request = a_request;
		if (isRequestName(m_request.name)) {
			logger::warn("[Trace] Refusing '{}': its header would replace the request file", m_request.name);
			return false;
		}

		std::unordered_map<const btRigidBody*, size_t> allBodies;
		for (size_t i = 0; i < a_bodies.size(); ++i)
			allBodies[&a_bodies[i]->m_rig] = i;

		std::vector<bool> selected(a_bodies.size(), false);
		bool any = false;
		for (size_t i = 0; i < a_bodies.size(); ++i) {
			if (a_request.filter.empty() || std::string_view(a_bodies[i]->m_name.c_str()).find(a_request.filter) != std::string_view::npos) {
				selected[i] = true;
				any = true;
			}
		}
		if (!any) {
			logger::warn("[Trace] No bones match filter '{}'", a_request.filter);
			return false;
		}

		std::vector<bool> boundary(a_bodies.size(), false);
		std::vector<btTypedConstraint*> constraints;
		for (int i = 0; i < a_constraints.size(); ++i) {
			btTypedConstraint* constraint = a_constraints[i];
			const auto a = allBodies.find(&constraint->getRigidBodyA());
			const auto b = allBodies.find(&constraint->getRigidBodyB());
			if (a == allBodies.end() || b == allBodies.end()) {
				logger::warn("[Trace] Skipping a constraint that joins a body no bone owns");
				continue;
			}
			if (!selected[a->second] && !selected[b->second])
				continue;
			if (!selected[a->second])
				boundary[a->second] = true;
			if (!selected[b->second])
				boundary[b->second] = true;
			constraints.push_back(constraint);
		}

		for (size_t i = 0; i < a_bodies.size(); ++i) {
			if (selected[i]) {
				m_bodyIndex[&a_bodies[i]->m_rig] = static_cast<int>(m_bones.size());
				m_bones.push_back(a_bodies[i]);
				m_boundary.push_back(false);
			}
		}
		for (size_t i = 0; i < a_bodies.size(); ++i) {
			if (boundary[i]) {
				m_bodyIndex[&a_bodies[i]->m_rig] = static_cast<int>(m_bones.size());
				m_bones.push_back(a_bodies[i]);
				m_boundary.push_back(true);
			}
		}

		uint64_t meshVertices = 0;
		for (TraceMesh& mesh : a_meshes) {
			const bool recorded = std::any_of(mesh.systemBodies.begin(), mesh.systemBodies.end(), [this](const btRigidBody* a_body) { return m_bodyIndex.contains(a_body); });
			if (recorded && mesh.positions) {
				meshVertices += mesh.vertexCount;
				m_meshes.push_back(std::move(mesh));
			}
		}
		auto resolve = [this](TraceMesh::BoneRef& a_bone) {
			const auto it = m_bodyIndex.find(a_bone.rig);
			a_bone.body = it == m_bodyIndex.end() ? -1 : it->second;
		};
		for (TraceMesh& mesh : m_meshes) {
			std::for_each(mesh.skinBones.begin(), mesh.skinBones.end(), resolve);
			std::for_each(mesh.canCollideWithBones.begin(), mesh.canCollideWithBones.end(), resolve);
			std::for_each(mesh.noCollideWithBones.begin(), mesh.noCollideWithBones.end(), resolve);
		}

		m_meshVertexCount = meshVertices;
		const uint64_t projectedBytes = stepRecordBytes(m_bones.size(), m_meshes.size(), meshVertices) * m_request.steps;
		if (projectedBytes > kMaxTraceBytes) {
			logger::warn("[Trace] Refusing '{}': {} steps of {} bodies would take {} MiB, over the {} MiB limit", m_request.name, m_request.steps, m_bones.size(), projectedBytes >> 20, kMaxTraceBytes >> 20);
			reset();
			return false;
		}

		m_solverInfo = a_solverInfo;
		m_gravity = a_gravity;
		m_startWind = { m_windEnabled, m_windSpeed, m_windTime };

		snapshot(constraints);

		std::error_code error;
		std::filesystem::create_directories(kTraceDirectory, error);
		const auto binPath = kTraceDirectory / (m_request.name + ".bin");
		const auto headerPath = kTraceDirectory / (m_request.name + ".json");
		for (const auto& path : { binPath, headerPath }) {
			if (std::filesystem::exists(path, error) && !std::filesystem::is_regular_file(path, error)) {
				logger::warn("[Trace] Refusing '{}': {} is not a file", m_request.name, path.string());
				reset();
				return false;
			}
		}
		m_bin.open(binPath, std::ios::binary | std::ios::trunc);
		if (!m_bin) {
			logger::warn("[Trace] Cannot open {}", binPath.string());
			reset();
			return false;
		}

		m_stepsRecorded = 0;
		m_ended = "running";
		if (!writeHeader()) {
			reset();
			return false;
		}
		m_active = true;
		logger::info("[Trace] Recording {} steps of {} bodies, {} constraints and {} meshes to {}", m_request.steps, m_bones.size(), m_constraintCount, m_meshes.size(), m_request.name);
		return true;
	}

	void TraceRecorder::snapshot(const std::vector<btTypedConstraint*>& a_constraints)
	{
		for (size_t i = 0; i < m_bones.size(); ++i)
			m_bodiesJson.push_back(describeBody(*m_bones[i], m_boundary[i]));
		for (btTypedConstraint* constraint : a_constraints) {
			m_constraintsJson.push_back(describeConstraint(*constraint, true));
			m_constraintState.push_back(describeConstraint(*constraint, false));
		}
		m_constraintCount = a_constraints.size();
		m_constraints = a_constraints;
		m_bodyState = m_bodiesJson;
		m_solverState = describeSolver(m_solverInfo);
	}

	std::string TraceRecorder::collectChanges()
	{
		rapidjson::StringBuffer buffer;
		Writer writer(buffer);
		writer.StartObject();
		bool changed = writeChanged(writer, "bodies", m_bodyState, [this](size_t a_index) { return describeBody(*m_bones[a_index], m_boundary[a_index]); });
		changed |= writeChanged(writer, "constraints", m_constraintState, [this](size_t a_index) { return describeConstraint(*m_constraints[a_index], false); });
		std::string solver = describeSolver(*m_frameSolverInfo);
		if (solver != m_solverState) {
			writer.Key("solver");
			writer.RawValue(solver.c_str(), solver.size(), rapidjson::kObjectType);
			m_solverState = std::move(solver);
			changed = true;
		}
		writer.EndObject();
		return changed ? std::string(buffer.GetString()) : std::string();
	}

	std::string TraceRecorder::describeBody(const SkinnedMeshBone& a_bone, bool a_boundary) const
	{
		rapidjson::StringBuffer buffer;
		Writer writer(buffer);
		writeBody(writer, a_bone, a_boundary);
		return buffer.GetString();
	}

	std::string TraceRecorder::describeConstraint(btTypedConstraint& a_constraint, bool a_history) const
	{
		rapidjson::StringBuffer buffer;
		Writer writer(buffer);
		writer.StartObject();
		writer.Key("bodyA");
		writer.Int(m_bodyIndex.at(&a_constraint.getRigidBodyA()));
		writer.Key("bodyB");
		writer.Int(m_bodyIndex.at(&a_constraint.getRigidBodyB()));
		writer.Key("enabled");
		writer.Bool(a_constraint.isEnabled());
		if (auto* generic = dynamic_cast<Generic6DofConstraint*>(&a_constraint))
			writeGeneric6Dof(writer, *generic);
		else if (auto* cone = dynamic_cast<ConeTwistConstraint*>(&a_constraint))
			writeConeTwist(writer, *cone);
		else if (auto* spring = dynamic_cast<StiffSpringConstraint*>(&a_constraint))
			writeStiffSpring(writer, *spring, a_history);
		else {
			writer.Key("type");
			writer.String("unknown");
		}
		writer.EndObject();
		return buffer.GetString();
	}

	void TraceRecorder::recordPre(float a_timeStep)
	{
		if (!m_active)
			return;

		// Scale, kinematic and solver changes land between frames, so the first step of a frame carries them.
		std::string changes;
		if (m_frameSolverInfo) {
			changes = collectChanges();
			m_frameSolverInfo = nullptr;
		}

		m_recordStart = static_cast<uint64_t>(m_bin.tellp());
		const uint64_t recordBytes = stepRecordBytes(m_bones.size(), m_meshes.size(), m_meshVertexCount) + (changes.empty() ? 0 : sizeof(uint32_t) + changes.size());
		if (m_recordStart + recordBytes > kMaxTraceBytes) {
			finish("size limit");
			return;
		}

		uint32_t flags = (m_windEnabled && !btFuzzyZero(m_windSpeed.length())) ? kStepFlagWind : 0;
		if (!changes.empty())
			flags |= kStepFlagState;
		m_bin.write(reinterpret_cast<const char*>(&m_frame), sizeof(m_frame));
		writeFloats(m_bin, &a_timeStep, 1);
		const float offset[3] = { m_frameOffset.x(), m_frameOffset.y(), m_frameOffset.z() };
		writeFloats(m_bin, offset, 3);
		m_bin.write(reinterpret_cast<const char*>(&flags), sizeof(flags));
		if (!changes.empty()) {
			const auto size = static_cast<uint32_t>(changes.size());
			m_bin.write(reinterpret_cast<const char*>(&size), sizeof(size));
			m_bin.write(changes.data(), static_cast<std::streamsize>(changes.size()));
		}

		for (const auto& bone : m_bones) {
			const btRigidBody& body = bone->m_rig;
			const btVector3& position = body.getWorldTransform().getOrigin();
			btQuaternion rotation;
			body.getWorldTransform().getBasis().getRotation(rotation);
			const btVector3& linear = body.getLinearVelocity();
			const btVector3& angular = body.getAngularVelocity();
			const btVector3& interpolationLinear = body.getInterpolationLinearVelocity();
			const btVector3& interpolationAngular = body.getInterpolationAngularVelocity();
			const btVector3& force = body.getTotalForce();
			const btVector3& torque = body.getTotalTorque();
			const float values[kPreFloatsPerBody] = {
				position.x(), position.y(), position.z(),
				rotation.x(), rotation.y(), rotation.z(), rotation.w(),
				linear.x(), linear.y(), linear.z(),
				angular.x(), angular.y(), angular.z(),
				interpolationLinear.x(), interpolationLinear.y(), interpolationLinear.z(),
				interpolationAngular.x(), interpolationAngular.y(), interpolationAngular.z(),
				force.x(), force.y(), force.z(),
				torque.x(), torque.y(), torque.z(),
				body.isStaticOrKinematicObject() ? 1.0f : 0.0f
			};
			writeFloats(m_bin, values, kPreFloatsPerBody);
		}
	}

	void TraceRecorder::recordContacts(btDispatcher* a_dispatcher)
	{
		if (!m_active)
			return;

		m_contactBlock.assign(sizeof(uint32_t), 0);
		uint32_t count = 0;
		auto indexOf = [this](const btCollisionObject* a_object) {
			const auto it = m_bodyIndex.find(btRigidBody::upcast(a_object));
			return it == m_bodyIndex.end() ? -1 : it->second;
		};
		auto append = [this](const void* a_data, size_t a_size) {
			const char* bytes = static_cast<const char*>(a_data);
			m_contactBlock.insert(m_contactBlock.end(), bytes, bytes + a_size);
		};
		auto velocityAt = [](const btCollisionObject* a_object, const btVector3& a_point) {
			const btRigidBody* body = btRigidBody::upcast(a_object);
			return body ? body->getVelocityInLocalPoint(a_point - body->getCenterOfMassPosition()) : btVector3(0, 0, 0);
		};
		for (int i = 0; i < a_dispatcher->getNumManifolds(); ++i) {
			const btPersistentManifold* manifold = a_dispatcher->getManifoldByIndexInternal(i);
			const int32_t bodyA = indexOf(manifold->getBody0());
			const int32_t bodyB = indexOf(manifold->getBody1());
			if (bodyA < 0 && bodyB < 0)
				continue;
			for (int j = 0; j < manifold->getNumContacts(); ++j) {
				const btManifoldPoint& point = manifold->getContactPoint(j);
				const btVector3 velocityA = velocityAt(manifold->getBody0(), point.m_positionWorldOnA);
				const btVector3 velocityB = velocityAt(manifold->getBody1(), point.m_positionWorldOnB);
				const float values[kContactFloats] = {
					point.m_positionWorldOnA.x(), point.m_positionWorldOnA.y(), point.m_positionWorldOnA.z(),
					point.m_positionWorldOnB.x(), point.m_positionWorldOnB.y(), point.m_positionWorldOnB.z(),
					point.m_normalWorldOnB.x(), point.m_normalWorldOnB.y(), point.m_normalWorldOnB.z(),
					point.getDistance(), point.m_appliedImpulse, point.m_combinedFriction,
					velocityA.x(), velocityA.y(), velocityA.z(), velocityB.x(), velocityB.y(), velocityB.z()
				};
				append(&bodyA, sizeof(bodyA));
				append(&bodyB, sizeof(bodyB));
				append(values, sizeof(values));
				++count;
			}
		}
		std::memcpy(m_contactBlock.data(), &count, sizeof(count));
	}

	void TraceRecorder::recordPost()
	{
		if (!m_active)
			return;

		// Contacts are known only now, so a record they push over the limit is cut off at its start.
		const uint64_t restBytes = m_bones.size() * kPostFloatsPerBody * sizeof(float) + std::max<uint64_t>(m_contactBlock.size(), sizeof(uint32_t)) +
		                           m_meshes.size() * sizeof(uint32_t) + m_meshVertexCount * kMeshVertexFloats * sizeof(float);
		if (static_cast<uint64_t>(m_bin.tellp()) + restBytes > kMaxTraceBytes) {
			m_bin.close();
			std::error_code error;
			std::filesystem::resize_file(kTraceDirectory / (m_request.name + ".bin"), m_recordStart, error);
			finish("size limit");
			return;
		}

		for (const auto& bone : m_bones) {
			const btRigidBody& body = bone->m_rig;
			const btVector3& position = body.getWorldTransform().getOrigin();
			btQuaternion rotation;
			body.getWorldTransform().getBasis().getRotation(rotation);
			const btVector3& linear = body.getLinearVelocity();
			const btVector3& angular = body.getAngularVelocity();
			const float values[kPostFloatsPerBody] = {
				position.x(), position.y(), position.z(),
				rotation.x(), rotation.y(), rotation.z(), rotation.w(),
				linear.x(), linear.y(), linear.z(),
				angular.x(), angular.y(), angular.z()
			};
			writeFloats(m_bin, values, kPostFloatsPerBody);
		}

		if (m_contactBlock.empty()) {
			const uint32_t none = 0;
			m_bin.write(reinterpret_cast<const char*>(&none), sizeof(none));
		} else {
			m_bin.write(m_contactBlock.data(), static_cast<std::streamsize>(m_contactBlock.size()));
			m_contactBlock.clear();
		}

		for (const TraceMesh& mesh : m_meshes) {
			const uint32_t flags = (mesh.disabled && *mesh.disabled) ? kMeshFlagDisabled : 0;
			m_bin.write(reinterpret_cast<const char*>(&flags), sizeof(flags));
			writeFloats(m_bin, mesh.positions, static_cast<size_t>(mesh.vertexCount) * kMeshVertexFloats);
		}

		// Flushed so stepsRecorded never counts a step whose bytes are still buffered.
		m_bin.flush();
		if (!m_bin) {
			logger::warn("[Trace] Write to {}.bin failed after {} steps", m_request.name, m_stepsRecorded);
			finish("write error");
			return;
		}
		if (++m_stepsRecorded >= m_request.steps)
			finish("complete");
	}

	void TraceRecorder::stop()
	{
		if (m_active)
			finish("stopped");
	}

	void TraceRecorder::removeSystem(const void* a_system)
	{
		if (m_active && std::any_of(m_meshes.begin(), m_meshes.end(), [a_system](const TraceMesh& a_mesh) { return a_mesh.system == a_system; }))
			finish("mesh removed");
	}

	void TraceRecorder::bodyRemoved(const btRigidBody& a_body)
	{
		if (m_active && m_bodyIndex.contains(&a_body))
			finish("body removed");
	}

	void TraceRecorder::constraintRemoved(const btTypedConstraint* a_constraint)
	{
		if (m_active && std::find(m_constraints.begin(), m_constraints.end(), a_constraint) != m_constraints.end())
			finish("constraint removed");
	}

	void TraceRecorder::finish(const char* a_reason)
	{
		m_bin.close();
		m_ended = a_reason;
		const std::string name = m_request.name;
		const uint32_t steps = m_stepsRecorded;
		if (writeHeader())
			logger::info("[Trace] Wrote {} steps to {} ({})", steps, name, a_reason);
		else
			logger::warn("[Trace] Recorded {} steps to {}.bin but could not finalize {}.json", steps, name, name);
		reset();
	}

	void TraceRecorder::reset()
	{
		if (m_bin.is_open())
			m_bin.close();
		m_active = false;
		m_bones.clear();
		m_boundary.clear();
		m_bodyIndex.clear();
		m_bodiesJson.clear();
		m_constraintsJson.clear();
		m_constraintCount = 0;
		m_meshes.clear();
		m_contactBlock.clear();
		m_meshVertexCount = 0;
		m_constraints.clear();
		m_bodyState.clear();
		m_constraintState.clear();
		m_solverState.clear();
		m_frameSolverInfo = nullptr;
	}

	bool TraceRecorder::writeHeader() const
	{
		rapidjson::StringBuffer buffer;
		Writer writer(buffer);
		writer.StartObject();
		writer.Key("version");
		writer.Uint(kFormatVersion);
		writer.Key("steps");
		writer.Uint(m_request.steps);
		writer.Key("stepsRecorded");
		writer.Uint(m_stepsRecorded);
		writer.Key("ended");
		writer.String(m_ended);
		writer.Key("filter");
		writer.String(m_request.filter.c_str());
		writer.Key("worldGravity");
		writeVector(writer, m_gravity);
		writer.Key("wind");
		writer.StartObject();
		writer.Key("enabled");
		writer.Bool(m_startWind.enabled);
		writer.Key("speed");
		writeVector(writer, m_startWind.speed);
		writer.Key("time");
		writer.Double(m_startWind.time);
		writer.EndObject();
		writer.Key("solver");
		writeSolverInfo(writer, m_solverInfo);

		writer.Key("layout");
		writer.StartObject();
		writer.Key("stepHeader");
		writer.String("uint32 frame, float32 timeStep, float32[3] frameOffset, uint32 flags (bit 0: wind was applied this frame; bit 1: a state block follows)");
		writer.Key("state");
		writer.String("uint32 byteCount, then UTF-8 JSON {bodies?, constraints?: [{index, value}], solver?}: each value replaces that body, constraint or the solver settings from this step on, as when a bone's scale changes its mass and its constraints. Constraint values omit the stiff spring's oldDiff, which carries on from the replay");
		writer.Key("pre");
		writer.String("per body float32[26]: position(3) rotationXYZW(4) linearVelocity(3) angularVelocity(3) interpolationLinearVelocity(3) interpolationAngularVelocity(3) totalForce(3) totalTorque(3) kinematic(1.0 or 0.0)");
		writer.Key("post");
		writer.String("per body float32[13]: position(3) rotationXYZW(4) linearVelocity(3) angularVelocity(3)");
		writer.Key("stepOrder");
		writer.String("stepHeader, state when flagged, pre for every body, post for every body, contacts, vertices of every mesh; repeated per step. Once ended is not \"running\", stepsRecorded is the step count. A header still \"running\" means the trace was cut off: read records in order and drop a last record that ends early");
		writer.Key("contacts");
		writer.String("uint32 count, then per contact: int32 bodyA, int32 bodyB (-1 when not recorded), float32[18]: pointOnA(3) pointOnB(3) normalOnB(3) distance appliedImpulse (0 unless solverMode warm-starts) combinedFriction velocityOfBodyAAtPoint(3) velocityOfBodyBAtPoint(3)");
		writer.Key("meshVertices");
		writer.String("per mesh: uint32 flags (bit 0: disabled, so collision skipped the mesh and its vertices kept their last pose), then vertexCount x float32[4]: position(3) marginMultiplier(1), as the step's collision detection posed them");
		writer.Key("forces");
		writer.String("totalForce and totalTorque are read before the step and already include gravity and wind, so a replay that applies them must not also apply the body's gravity");
		writer.Key("boundary");
		writer.String("a body marked boundary is outside the filter and is recorded only because a selected body's constraint joins it; replay it from its recorded pose");
		writer.Key("meshBones");
		writer.String("a mesh's skinBones, canCollideWithBones and noCollideWithBones give each bone's index in bodies, or -1 when the bone is not recorded; names can repeat across systems, indices do not");
		writer.EndObject();

		writer.Key("bodies");
		writer.StartArray();
		for (const std::string& body : m_bodiesJson)
			writer.RawValue(body.c_str(), body.size(), rapidjson::kObjectType);
		writer.EndArray();

		writer.Key("constraints");
		writer.StartArray();
		for (const std::string& constraint : m_constraintsJson)
			writer.RawValue(constraint.c_str(), constraint.size(), rapidjson::kObjectType);
		writer.EndArray();

		writer.Key("meshes");
		writer.StartArray();
		for (const TraceMesh& mesh : m_meshes)
			writeMesh(writer, mesh);
		writer.EndArray();
		writer.EndObject();

		// Staged and renamed into place, so a failed write keeps the previous header readable.
		const auto path = kTraceDirectory / (m_request.name + ".json");
		auto staged = path;
		staged += ".tmp";
		std::ofstream out(staged, std::ios::trunc);
		out << buffer.GetString();
		out.close();
		std::error_code error;
		if (out)
			std::filesystem::rename(staged, path, error);
		if (!out || error) {
			logger::warn("[Trace] Cannot write {}", path.string());
			std::filesystem::remove(staged, error);
			return false;
		}
		return true;
	}
}
