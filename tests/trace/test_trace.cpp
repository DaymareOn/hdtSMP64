
#include "test_support.h"

#include "hdtStiffSpringConstraint.h"

#include <cmath>
#include <limits>
#include <new>
#include <utility>

namespace
{
	const btTransform identity = btTransform::getIdentity();
	constexpr uint32_t kMaxSteps = 36000;

	void clearRequest()
	{
		std::error_code error;
		std::filesystem::remove(repro::requestFile, error);
	}
}

TEST_CASE("request: a missing steps field is refused and the request file is consumed")
{
	using namespace repro;
	hdt::TraceRecorder recorder;
	hdt::TraceRequest request;
	writeRequest(R"({"name":"t_nosteps"})");
	CHECK_FALSE(pollOnce(recorder, request));
	CHECK_FALSE(std::filesystem::exists(requestFile));
}

TEST_CASE("request: steps is capped")
{
	using namespace repro;
	hdt::TraceRecorder recorder;
	hdt::TraceRequest request;
	writeRequest(R"({"name":"t_huge","steps":4294967295})");
	REQUIRE(pollOnce(recorder, request));
	CHECK_FALSE(request.stop);
	CHECK(request.steps == kMaxSteps);
}

TEST_CASE("request: steps 0 and stop true are stop requests")
{
	using namespace repro;
	hdt::TraceRecorder recorder;
	hdt::TraceRequest request;
	writeRequest(R"({"steps":0})");
	REQUIRE(pollOnce(recorder, request));
	CHECK(request.stop);
	writeRequest(R"({"stop":true})");
	REQUIRE(pollOnce(recorder, request));
	CHECK(request.stop);
}

TEST_CASE("request: a start request waits while a trace runs and a stop request ends it with a valid header")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("A", 1.0f) };
	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_stop", "", 1000));
	step(recorder);
	step(recorder);

	hdt::TraceRequest request;
	writeRequest(R"({"name":"t_other","steps":1})");
	CHECK_FALSE(pollOnce(recorder, request));
	CHECK(recorder.active());
	CHECK(std::filesystem::exists(requestFile));

	writeRequest(R"({"stop":true})");
	REQUIRE(pollOnce(recorder, request));
	REQUIRE(request.stop);
	recorder.stop();
	CHECK_FALSE(recorder.active());

	const auto header = readHeader("t_stop");
	REQUIRE(header.IsObject());
	CHECK(header["steps"].GetUint() == 1000);
	CHECK(header["stepsRecorded"].GetUint() == 2);
	CHECK(std::string(header["ended"].GetString()) == "stopped");
	clearRequest();
}

TEST_CASE("begin: a trace projected over the size limit is refused")
{
	using namespace repro;
	Scene scene;
	for (int i = 0; i < 500; ++i)
		scene.bones.push_back(makeBone("B", 1.0f));
	hdt::TraceRecorder recorder;
	CHECK_FALSE(scene.begin(recorder, "t_big", "", kMaxSteps));
	CHECK_FALSE(recorder.active());
	CHECK_FALSE(std::filesystem::exists(binPath("t_big")));
}

TEST_CASE("begin: a trace named like the request file is refused, so its header cannot become a request")
{
	using namespace repro;
	clearRequest();
	Scene scene;
	scene.bones = { makeBone("A", 1.0f) };
	hdt::TraceRecorder recorder;
	CHECK_FALSE(scene.begin(recorder, "Request", "", 2));
	CHECK_FALSE(recorder.active());
	CHECK_FALSE(std::filesystem::exists(requestFile));
}

TEST_CASE("record: each counted step is on disk while the trace still runs")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("A", 1.0f) };
	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_flushed", "", 5));
	step(recorder);
	step(recorder);
	REQUIRE(recorder.active());
	CHECK(std::filesystem::file_size(binPath("t_flushed")) == 2 * stepRecordBytes(1));
	recorder.stop();
}

TEST_CASE("record size: a step is the header plus 26 pre and 13 post floats per body")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("A", 1.0f), makeBone("B", 1.0f) };
	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_size", "", 3));
	for (int i = 0; i < 3; ++i)
		step(recorder);
	CHECK(std::filesystem::file_size(binPath("t_size")) == 3 * stepRecordBytes(2));
}

TEST_CASE("header: written when the trace starts, so an interrupted trace can be decoded")
{
	using namespace repro;
	{
		Scene scene;
		scene.bones = { makeBone("A", 1.0f) };
		hdt::TraceRecorder recorder;
		REQUIRE(scene.begin(recorder, "t_interrupted", "", 5));
		step(recorder);
		step(recorder);
	}
	const auto header = readHeader("t_interrupted");
	REQUIRE(header.IsObject());
	CHECK(header["version"].GetUint() == 1);
	CHECK(header["steps"].GetUint() == 5);
	CHECK(std::string(header["ended"].GetString()) == "running");

	// A reader recovers the whole records of a cut-off trace and ignores a partial one at the end.
	{
		std::ofstream(binPath("t_interrupted"), std::ios::binary | std::ios::app) << "partial";
	}
	const uint64_t stepBytes = header["layout"]["stepBytes"].GetUint64();
	CHECK(stepBytes == stepRecordBytes(1));
	CHECK(wholeRecords(readBin("t_interrupted"), 1) == 2);

	// A record carrying a state block is longer than stepBytes; the reader follows its byte count.
	{
		Scene scene;
		scene.bones = { makeBone("A", 1.0f) };
		hdt::TraceRecorder recorder;
		REQUIRE(scene.begin(recorder, "t_interrupted_state", "", 5));
		step(recorder, scene.solverInfo);
		scene.bones[0]->m_rig.setMassProps(4.0f, btVector3(1, 1, 1));
		step(recorder, scene.solverInfo);
	}
	{
		std::ofstream(binPath("t_interrupted_state"), std::ios::binary | std::ios::app) << "partial";
	}
	const auto bin = readBin("t_interrupted_state");
	REQUIRE((readAt<uint32_t>(bin, stepRecordBytes(1) + 20) & 2) != 0);
	CHECK(bin.size() > 2 * stepRecordBytes(1) + 7);
	CHECK(wholeRecords(bin, 1) == 2);
}

TEST_CASE("header: a body leaving the world ends the trace")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("A", 1.0f), makeBone("B", 1.0f) };
	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_body_removed", "A", 5));
	step(recorder);
	recorder.bodyRemoved(scene.bones[1]->m_rig);
	CHECK(recorder.active());
	recorder.bodyRemoved(scene.bones[0]->m_rig);
	CHECK_FALSE(recorder.active());
	const auto header = readHeader("t_body_removed");
	REQUIRE(header.IsObject());
	CHECK(header["stepsRecorded"].GetUint() == 1);
	CHECK(std::string(header["ended"].GetString()) == "body removed");
}

TEST_CASE("request: an unreadable request is left in place while a trace runs")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("A", 1.0f) };
	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_partial", "", 5));
	hdt::TraceRequest request;
	writeRequest(R"({"stop":)");
	CHECK_FALSE(pollOnce(recorder, request));
	CHECK(std::filesystem::exists(requestFile));
	recorder.stop();
	clearRequest();
}

TEST_CASE("constraints: motor settings are exported and a non-finite value is written as null")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("A", 1.0f), makeBone("B", 0.0f) };
	hdt::Generic6DofConstraint constraint(scene.bones[0]->m_rig, scene.bones[1]->m_rig, identity, identity);
	constraint.enableMotor(0, true);
	constraint.setTargetVelocity(0, 2.0f);
	constraint.setMaxMotorForce(0, 3.0f);
	constraint.getTranslationalLimitMotor()->m_springStiffnessLimited[1] = true;
	constraint.getTranslationalLimitMotor()->m_springStiffness[2] = std::numeric_limits<float>::quiet_NaN();
	scene.constraints.push_back(&constraint);

	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_motor", "", 1));
	step(recorder);

	const auto header = readHeader("t_motor");
	REQUIRE(header.IsObject());
	const auto& linear = header["constraints"][0]["linear"];
	CHECK(linear["motorEnabled"][0].GetBool());
	CHECK(linear["targetVelocity"][0].GetDouble() == doctest::Approx(2.0));
	CHECK(linear["maxMotorForce"][0].GetDouble() == doctest::Approx(3.0));
	CHECK(linear["springStiffnessLimited"][1].GetBool());
	CHECK(linear["springStiffness"][2].IsNull());
	CHECK(header["constraints"][0]["angular"][0].HasMember("targetVelocity"));
}

TEST_CASE("header: a finished trace reports what was recorded")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("A", 1.0f) };
	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_done", "", 2));
	step(recorder);
	step(recorder);
	CHECK_FALSE(recorder.active());
	const auto header = readHeader("t_done");
	REQUIRE(header.IsObject());
	CHECK(header["stepsRecorded"].GetUint() == 2);
	CHECK(std::string(header["ended"].GetString()) == "complete");
}

TEST_CASE("constraints: a constraint leaving the world ends the trace, so it is not read again")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("NPC L Breast", 1.0f), makeBone("NPC Spine2 [Spn2]", 0.0f) };
	alignas(hdt::Generic6DofConstraint) unsigned char storage[sizeof(hdt::Generic6DofConstraint)];
	auto* constraint = new (storage) hdt::Generic6DofConstraint(scene.bones[0]->m_rig, scene.bones[1]->m_rig, identity, identity);
	scene.constraints.push_back(constraint);
	hdt::Generic6DofConstraint other(scene.bones[0]->m_rig, scene.bones[1]->m_rig, identity, identity);

	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_freed", "", 2));
	step(recorder);

	recorder.constraintRemoved(&other);
	CHECK(recorder.active());
	recorder.constraintRemoved(constraint);
	CHECK_FALSE(recorder.active());
	constraint->~Generic6DofConstraint();
	std::memset(storage, 0xDD, sizeof(storage));

	CHECK_NOTHROW(step(recorder));
	const auto header = readHeader("t_freed");
	REQUIRE(header.IsObject());
	CHECK(header["stepsRecorded"].GetUint() == 1);
	CHECK(std::string(header["ended"].GetString()) == "constraint removed");
	REQUIRE(header["constraints"].Size() == 1);
	CHECK(std::string(header["constraints"][0]["type"].GetString()) == "generic6dofSpring2");
}

TEST_CASE("state: what a frame changes is written before its first step, and the header keeps the start values")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("A", 1.0f), makeBone("B", 0.0f) };
	hdt::Generic6DofConstraint constraint(scene.bones[0]->m_rig, scene.bones[1]->m_rig, identity, identity);
	scene.constraints.push_back(&constraint);

	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_state", "", 5));
	step(recorder, scene.solverInfo);

	// What a bone scale change does: new mass and a rescaled constraint.
	scene.bones[0]->m_rig.setMassProps(8.0f, btVector3(1, 1, 1));
	constraint.getTranslationalLimitMotor()->m_upperLimit.setX(2.0f);
	recorder.beginFrame(btVector3(0, 0, 0), scene.solverInfo);
	recorder.recordPre(kStep);
	recorder.recordPost();
	recorder.recordPre(kStep);
	recorder.recordPost();

	scene.solverInfo.m_numIterations = 3;
	step(recorder, scene.solverInfo);
	step(recorder, scene.solverInfo);

	const auto bin = readBin("t_state");
	const size_t plain = stepRecordBytes(2);
	auto stateAt = [&](size_t a_offset) {
		REQUIRE((readAt<uint32_t>(bin, a_offset + 20) & 2) != 0);
		const auto size = readAt<uint32_t>(bin, a_offset + 24);
		rapidjson::Document state;
		state.Parse(bin.data() + a_offset + 28, size);
		REQUIRE(state.IsObject());
		return std::make_pair(std::move(state), plain + 4 + size);
	};

	size_t offset = 0;
	CHECK((readAt<uint32_t>(bin, offset + 20) & 2) == 0);
	offset += plain;

	auto [scaled, scaledBytes] = stateAt(offset);
	REQUIRE(scaled["bodies"].Size() == 1);
	CHECK(scaled["bodies"][0]["index"].GetUint() == 0);
	CHECK(scaled["bodies"][0]["value"]["inverseMass"].GetDouble() == doctest::Approx(0.125));
	REQUIRE(scaled["constraints"].Size() == 1);
	CHECK(scaled["constraints"][0]["value"]["linear"]["upper"][0].GetDouble() == doctest::Approx(2.0));
	CHECK_FALSE(scaled.HasMember("solver"));
	offset += scaledBytes;

	CHECK((readAt<uint32_t>(bin, offset + 20) & 2) == 0);
	offset += plain;

	auto [solver, solverBytes] = stateAt(offset);
	CHECK(solver["solver"]["iterations"].GetInt() == 3);
	CHECK_FALSE(solver.HasMember("bodies"));
	CHECK_FALSE(solver.HasMember("constraints"));
	offset += solverBytes;

	CHECK((readAt<uint32_t>(bin, offset + 20) & 2) == 0);
	CHECK(bin.size() == offset + plain);

	const auto header = readHeader("t_state");
	REQUIRE(header.IsObject());
	CHECK(header["bodies"][0]["inverseMass"].GetDouble() == doctest::Approx(1.0));
	CHECK(header["solver"]["iterations"].GetInt() == btContactSolverInfo().m_numIterations);
}

TEST_CASE("state: a stiff spring's history is only in the start snapshot")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("A", 1.0f), makeBone("B", 0.0f) };
	hdt::StiffSpringConstraint spring(scene.bones[0]->m_rig, scene.bones[1]->m_rig, btVector3(0, 0, 0), btVector3(0, 0, 0));
	spring.m_boneA = scene.bones[0].get();
	spring.m_boneB = scene.bones[1].get();
	scene.constraints.push_back(&spring);

	spring.m_history = 0.75f;

	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_spring_state", "", 3));
	step(recorder, scene.solverInfo);
	spring.m_history = 0.5f;
	step(recorder, scene.solverInfo);
	spring.m_history = 0.25f;
	spring.m_minDistance = 4.0f;
	step(recorder, scene.solverInfo);

	const auto bin = readBin("t_spring_state");
	const size_t plain = stepRecordBytes(2);
	CHECK((readAt<uint32_t>(bin, plain + 20) & 2) == 0);
	const size_t third = 2 * plain;
	REQUIRE((readAt<uint32_t>(bin, third + 20) & 2) != 0);
	rapidjson::Document state;
	state.Parse(bin.data() + third + 28, readAt<uint32_t>(bin, third + 24));
	REQUIRE(state.IsObject());
	const auto& value = state["constraints"][0]["value"];
	CHECK(value["minDistance"].GetDouble() == doctest::Approx(4.0));
	CHECK_FALSE(value.HasMember("oldDiff"));
	CHECK(readHeader("t_spring_state")["constraints"][0]["oldDiff"].GetDouble() == doctest::Approx(0.75));
}

TEST_CASE("filter: the constraint holding a selected bone and its anchor are kept, the anchor marked boundary")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("NPC L Breast", 1.0f), makeBone("NPC Spine2 [Spn2]", 0.0f), makeBone("Unrelated", 1.0f) };
	hdt::Generic6DofConstraint anchor(scene.bones[0]->m_rig, scene.bones[1]->m_rig, identity, identity);
	scene.constraints.push_back(&anchor);

	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_filter", "Breast", 1));
	step(recorder);

	const auto header = readHeader("t_filter");
	REQUIRE(header.IsObject());
	REQUIRE(header["bodies"].Size() == 2);
	CHECK(std::string(header["bodies"][0]["name"].GetString()) == "NPC L Breast");
	CHECK_FALSE(header["bodies"][0]["boundary"].GetBool());
	CHECK(std::string(header["bodies"][1]["name"].GetString()) == "NPC Spine2 [Spn2]");
	CHECK(header["bodies"][1]["boundary"].GetBool());
	REQUIRE(header["constraints"].Size() == 1);
	CHECK(header["constraints"][0]["bodyA"].GetInt() == 0);
	CHECK(header["constraints"][0]["bodyB"].GetInt() == 1);
}

TEST_CASE("filter: no match refuses the trace")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("A", 1.0f) };
	hdt::TraceRecorder recorder;
	CHECK_FALSE(scene.begin(recorder, "t_nomatch", "zzz", 1));
}

TEST_CASE("bodies: gravity is the effective acceleration, kinematic bodies carry none and no field double-scales it")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("Dynamic", 1.0f), makeBone("Kinematic", 0.0f) };
	scene.bones[0]->m_rig.setGravity(btVector3(0, 0, -4.9f));
	hdt::TraceRecorder recorder;
	REQUIRE(scene.begin(recorder, "t_bodies", "", 1));
	step(recorder);

	const auto header = readHeader("t_bodies");
	REQUIRE(header.IsObject());
	const auto& dynamic = header["bodies"][0];
	const auto& kinematic = header["bodies"][1];
	CHECK(dynamic["gravity"][2].GetDouble() == doctest::Approx(-4.9));
	CHECK_FALSE(dynamic.HasMember("gravityFactor"));
	CHECK_FALSE(dynamic.HasMember("centerOfMassOffset"));
	CHECK(kinematic["kinematic"].GetBool());
	CHECK_FALSE(kinematic.HasMember("gravity"));
}

TEST_CASE("step record: forces, the kinematic flag and the wind flag are recorded")
{
	using namespace repro;
	Scene scene;
	scene.bones = { makeBone("Dynamic", 1.0f), makeBone("Kinematic", 0.0f) };
	scene.bones[0]->m_rig.applyCentralForce(btVector3(1, 2, 3));
	scene.bones[0]->m_rig.applyTorque(btVector3(4, 5, 6));

	hdt::TraceRecorder recorder;
	recorder.setWorldState(true, btVector3(0, 100, 0), 1.5f);
	REQUIRE(scene.begin(recorder, "t_record", "", 2));
	step(recorder);
	recorder.setWorldState(true, btVector3(0, 0, 0), 1.5f);
	step(recorder);

	const auto bin = readBin("t_record");
	REQUIRE(bin.size() == 2 * stepRecordBytes(2));
	CHECK(readAt<uint32_t>(bin, 20) == 1);
	const size_t body0 = 24;
	const size_t body1 = body0 + 26 * sizeof(float);
	CHECK(readAt<float>(bin, body0 + 19 * sizeof(float)) == doctest::Approx(1.0f));
	CHECK(readAt<float>(bin, body0 + 24 * sizeof(float)) == doctest::Approx(6.0f));
	CHECK(readAt<float>(bin, body0 + 25 * sizeof(float)) == doctest::Approx(0.0f));
	CHECK(readAt<float>(bin, body1 + 25 * sizeof(float)) == doctest::Approx(1.0f));
	CHECK(readAt<uint32_t>(bin, stepRecordBytes(2) + 20) == 0);

	const auto header = readHeader("t_record");
	REQUIRE(header.IsObject());
	CHECK(header["wind"]["enabled"].GetBool());
	CHECK(header["wind"]["speed"][1].GetDouble() == doctest::Approx(100.0));
	CHECK(header["wind"]["time"].GetDouble() == doctest::Approx(1.5));
}
