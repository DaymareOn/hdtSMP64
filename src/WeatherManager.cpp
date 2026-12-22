#include "WeatherManager.h"
#include "hdtSkyrimPhysicsWorld.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace hdt
{
	WeatherManager* WeatherManager::get()
	{
		static WeatherManager instance;
		return &instance;
	}

	int WeatherManager::randomGenerator(int min, int max)
	{
		std::uniform_int_distribution<int> dist(min, max);
		return dist(m_rng);
	}

	int WeatherManager::randomGeneratorLowMoreProbable(int lowerMin, int lowerMax, int higherMin, int higherMax, int probability)
	{
		std::uniform_int_distribution<int> dist(1, probability);

		if (dist(m_rng) == 1) {
			std::uniform_int_distribution<int> higher(higherMin, higherMax);
			return higher(m_rng);
		}

		std::uniform_int_distribution<int> lower(lowerMin, lowerMax);
		return lower(m_rng);
	}

	void WeatherManager::clearWind(float cooldown)
	{
		SkyrimPhysicsWorld::get()->setWind(RE::NiPoint3{ 0, 0, 0 }, 0.f, 1);
		m_precipDirection = RE::NiPoint3{ 0, 0, 0 };
		m_cooldown = cooldown;
	}

	void WeatherManager::runWeatherTickImpl(float delta)
	{
		m_cooldown -= delta;
		if (m_cooldown > 0.f)
			return;

		const auto world = SkyrimPhysicsWorld::get();
		const auto skyPtr = RE::Sky::GetSingleton();

		if (!skyPtr) {
			clearWind(LONG_COOLDOWN);  // remove wind immediately
			return;
		}

		const auto player = RE::PlayerCharacter::GetSingleton();
		if (!player || !player->loadedData) {
			clearWind(LONG_COOLDOWN);  // remove wind immediately
			return;
		}

		const auto cell = player->parentCell;
		if (!cell) {
			clearWind(SHORT_COOLDOWN);  // remove wind immediately
			return;
		}

		const auto worldSpace = cell->GetRuntimeData().worldSpace;
		if (!worldSpace) {
			clearWind(LONG_COOLDOWN);  // remove wind immediately
			return;
		}

		if (std::ranges::contains(NOT_EXTERIOR_WORLDS, worldSpace->formID)) {
			clearWind(LONG_COOLDOWN);  // remove wind immediately
			return;
		}

		static constexpr float DEG_TO_RAD = std::numbers::pi_v<float> / 180.0f;
		const int range = randomGeneratorLowMoreProbable(0, 5, 6, 50, 10);
		const float rangeF = range / 10.0f;

		if (skyPtr->currentWeather) {
			logger::debug(
				"Wind Speed: {:.2f}, Wind Angle (rad): {:.2f}, Weather Wind Speed: {:.2f} WindDir: {:.2f} WindDirRange: {:.2f}",
				skyPtr->windSpeed,
				skyPtr->windAngle,
				static_cast<float>(skyPtr->currentWeather->data.windSpeed),
				static_cast<float>(skyPtr->currentWeather->data.windDirection * 360.0f / 256.0f),
				static_cast<float>(skyPtr->currentWeather->data.windDirectionRange * 360.0f / 256.0f));
		} else {
			logger::debug("Wind Speed: {:.2f}, Wind Angle (rad): {:.2f}", skyPtr->windSpeed, skyPtr->windAngle);
		}

		// Sky::windAngle is already in radians and reflects the active weather's windDirection,
		// windDirectionRange drift, weather transitions, and any runtime wind mods.
		// Snow/rain travel along (cos(windAngle), sin(windAngle), 0).
		const int maxOffset = static_cast<int>(rangeF);
		const float randOffsetRad = static_cast<float>(randomGenerator(-maxOffset, maxOffset)) * DEG_TO_RAD;
		const float angleRad = skyPtr->windAngle + randOffsetRad;
		const RE::NiPoint3 direction{ std::cos(angleRad), std::sin(angleRad), 0.f };
		world->setWind(direction, world->m_windStrength * scaleSkyrim * skyPtr->windSpeed);

		m_precipDirection = direction;
		m_cooldown = SHORT_COOLDOWN;
	}
}
