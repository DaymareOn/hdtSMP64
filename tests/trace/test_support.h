#pragma once

#include <doctest/doctest.h>

#include "hdtGeneric6DofConstraint.h"
#include "hdtSkinnedMeshBone.h"
#include "hdtTraceRecorder.h"

#include <rapidjson/document.h>
#include <rapidjson/istreamwrapper.h>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

namespace repro
{
	inline const std::filesystem::path traceDirectory = "Data/SKSE/Plugins/hdtSMP64/trace";
	inline const std::filesystem::path requestFile = traceDirectory / "request.json";

	constexpr int kPollInterval = 30;
	constexpr float kStep = 1.0f / 60.0f;

	using BonePtr = std::shared_ptr<hdt::SkinnedMeshBone>;

	inline btSphereShape& sphere()
	{
		static btSphereShape shape(1.0f);
		return shape;
	}

	inline BonePtr makeBone(const char* a_name, float a_mass, const btTransform& a_transform = btTransform::getIdentity())
	{
		btVector3 inertia(0, 0, 0);
		if (a_mass > 0)
			sphere().calculateLocalInertia(a_mass, inertia);
		btRigidBody::btRigidBodyConstructionInfo info(a_mass, nullptr, &sphere(), inertia);
		info.m_startWorldTransform = a_transform;
		auto bone = std::make_shared<hdt::SkinnedMeshBone>(a_name, info);
		if (a_mass == 0)
			bone->m_rig.setCollisionFlags(bone->m_rig.getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
		bone->m_rig.setGravity(btVector3(0, 0, -9.8f));
		return bone;
	}

	struct Scene
	{
		std::vector<BonePtr> bones;
		btAlignedObjectArray<btTypedConstraint*> constraints;
		btContactSolverInfo solverInfo;
		btVector3 gravity{ 0, 0, -9.8f };
		std::vector<hdt::TraceMesh> meshes;

		bool begin(hdt::TraceRecorder& a_recorder, const char* a_name, const char* a_filter, uint32_t a_steps)
		{
			hdt::TraceRequest request;
			request.name = a_name;
			request.filter = a_filter;
			request.steps = a_steps;
			return a_recorder.begin(request, bones, constraints, solverInfo, gravity, meshes);
		}
	};

	inline uint64_t stepRecordBytes(size_t a_bodies, size_t a_meshes = 0, size_t a_meshVertices = 0) { return 24 + a_bodies * (26 + 13) * sizeof(float) + sizeof(uint32_t) + a_meshes * sizeof(uint32_t) + a_meshVertices * 4 * sizeof(float); }

	inline void step(hdt::TraceRecorder& a_recorder, const btContactSolverInfo& a_solverInfo = btContactSolverInfo())
	{
		a_recorder.beginFrame(btVector3(0, 0, 0), a_solverInfo);
		a_recorder.recordPre(kStep);
		a_recorder.recordPost();
	}

	inline std::filesystem::path headerPath(const char* a_name) { return traceDirectory / (std::string(a_name) + ".json"); }
	inline std::filesystem::path binPath(const char* a_name) { return traceDirectory / (std::string(a_name) + ".bin"); }

	inline rapidjson::Document readHeader(const char* a_name)
	{
		rapidjson::Document document;
		std::ifstream stream(headerPath(a_name));
		if (!stream) {
			document.SetNull();
			return document;
		}
		rapidjson::IStreamWrapper wrapper(stream);
		document.ParseStream(wrapper);
		return document;
	}

	inline std::vector<char> readBin(const char* a_name)
	{
		std::ifstream stream(binPath(a_name), std::ios::binary);
		return { std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>() };
	}

	template <class T>
	T readAt(const std::vector<char>& a_bytes, size_t a_offset)
	{
		T value;
		std::memcpy(&value, a_bytes.data() + a_offset, sizeof(T));
		return value;
	}

	/// Counts the whole records of a .bin as a reader recovers them: each step header's state flag says whether a
	/// byte count and state block follow, the contact count sizes the contact block, and a record that ends early is dropped.
	inline size_t wholeRecords(const std::vector<char>& a_bin, size_t a_bodies, size_t a_meshes = 0, size_t a_meshVertices = 0)
	{
		const size_t bodyBytes = a_bodies * (26 + 13) * sizeof(float);
		const size_t contactBytes = 2 * sizeof(int32_t) + 18 * sizeof(float);
		const size_t meshBytes = a_meshes * sizeof(uint32_t) + a_meshVertices * 4 * sizeof(float);
		size_t offset = 0;
		size_t records = 0;
		while (offset + 24 <= a_bin.size()) {
			size_t size = 24;
			if (readAt<uint32_t>(a_bin, offset + 20) & 2) {
				if (offset + 28 > a_bin.size())
					break;
				size += sizeof(uint32_t) + readAt<uint32_t>(a_bin, offset + 24);
			}
			size += bodyBytes;
			if (offset + size + sizeof(uint32_t) > a_bin.size())
				break;
			size += sizeof(uint32_t) + readAt<uint32_t>(a_bin, offset + size) * contactBytes + meshBytes;
			if (offset + size > a_bin.size())
				break;
			offset += size;
			++records;
		}
		return records;
	}

	inline void writeRequest(const std::string& a_json)
	{
		std::filesystem::create_directories(traceDirectory);
		std::ofstream(requestFile, std::ios::trunc) << a_json;
	}

	inline bool pollOnce(hdt::TraceRecorder& a_recorder, hdt::TraceRequest& a_request)
	{
		bool found = false;
		for (int i = 0; i < kPollInterval; ++i)
			found = a_recorder.pollRequest(a_request) || found;
		return found;
	}
}
