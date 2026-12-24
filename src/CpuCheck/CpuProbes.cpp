#include "CpuFeatures.h"

#include <Windows.h>
#include <intrin.h>

// Each probe runs instructions of one set that the builds of FSMP contain, on data the compiler cannot see through, and
// checks the result. The result matters: a CPU without LZCNT or TZCNT does not refuse them, it runs an older instruction
// that gives another number.
namespace hdt::cpu
{
	namespace
	{
		volatile float g_two = 2.0f;
		volatile int g_one = 1;
		volatile int g_zero = 0;

		__declspec(noinline) bool probeSse41() noexcept
		{
			const __m128 twos = _mm_set1_ps(g_two);
			const __m128 dot = _mm_dp_ps(twos, twos, 0x71);
			return _mm_cvtss_f32(_mm_blend_ps(twos, dot, 0x1)) == 12.0f;
		}

		__declspec(noinline) bool probeAvx() noexcept
		{
			alignas(32) float out[8];
			const __m256 twos = _mm256_set1_ps(g_two);
			_mm256_store_ps(out, _mm256_mul_ps(twos, twos));
			_mm256_zeroupper();
			return out[0] == 4.0f && out[7] == 4.0f;
		}

		__declspec(noinline) bool probeAvx2() noexcept
		{
			alignas(32) int out[8];
			const __m256i ones = _mm256_set1_epi32(g_one);
			_mm256_store_si256(reinterpret_cast<__m256i*>(out), _mm256_permutevar8x32_epi32(_mm256_add_epi32(ones, ones), ones));
			_mm256_zeroupper();
			return out[0] == 2 && out[7] == 2;
		}

		__declspec(noinline) bool probeFma() noexcept
		{
			const __m128 twos = _mm_set1_ps(g_two);
			return _mm_cvtss_f32(_mm_fmadd_ps(twos, twos, twos)) == 6.0f;
		}

		__declspec(noinline) bool probeF16c() noexcept
		{
			const __m128i halfPrecisionOne = _mm_cvtsi32_si128(0x3C00 * g_one);
			return _mm_cvtss_f32(_mm_cvtph_ps(halfPrecisionOne)) == 1.0f;
		}

		__declspec(noinline) bool probeBmi1() noexcept
		{
			return _andn_u32(static_cast<unsigned>(g_one), 3u) == 2u && _tzcnt_u32(static_cast<unsigned>(g_zero)) == 32u;
		}

		__declspec(noinline) bool probeBmi2() noexcept
		{
			return _bzhi_u32(0xFFu * static_cast<unsigned>(g_one), 4u) == 0xFu;
		}

		__declspec(noinline) bool probeLzcnt() noexcept
		{
			return __lzcnt(static_cast<unsigned>(g_one)) == 31u;
		}

		__declspec(noinline) bool probeAvx512F() noexcept
		{
			alignas(64) float out[16];
			const __m512 twos = _mm512_set1_ps(g_two);
			_mm512_store_ps(out, _mm512_mul_ps(twos, twos));
			_mm256_zeroupper();
			return out[0] == 4.0f && out[15] == 4.0f;
		}

		__declspec(noinline) bool probeAvx512Dq() noexcept
		{
			constexpr int kPositiveZero = 0x02;
			return _mm_fpclass_ss_mask(_mm_set_ss(static_cast<float>(g_zero)), kPositiveZero) == 1;
		}

		__declspec(noinline) bool probeAvx512Cd() noexcept
		{
			const __m512i leadingZeros = _mm512_lzcnt_epi32(_mm512_set1_epi32(g_one));
			const int first = _mm_cvtsi128_si32(_mm512_castsi512_si128(leadingZeros));
			_mm256_zeroupper();
			return first == 31;
		}

		__declspec(noinline) bool probeAvx512Bw() noexcept
		{
			const __m512i ones = _mm512_set1_epi8(static_cast<char>(g_one));
			const __mmask64 equal = _mm512_cmpeq_epi8_mask(_mm512_add_epi8(ones, ones), _mm512_set1_epi8(2));
			_mm256_zeroupper();
			return equal == ~__mmask64{ 0 };
		}

		__declspec(noinline) bool probeAvx512Vl() noexcept
		{
			alignas(32) float out[8];
			const __m256 twos = _mm256_set1_ps(g_two);
			_mm256_store_ps(out, _mm256_mask_mul_ps(twos, static_cast<__mmask8>(g_one), twos, twos));
			_mm256_zeroupper();
			return out[0] == 4.0f && out[1] == 2.0f;
		}

		bool runProbe(Feature feature) noexcept
		{
			switch (feature) {
			case Feature::Sse41:
				return probeSse41();
			case Feature::Avx:
				return probeAvx();
			case Feature::Avx2:
				return probeAvx2();
			case Feature::Fma:
				return probeFma();
			case Feature::F16c:
				return probeF16c();
			case Feature::Bmi1:
				return probeBmi1();
			case Feature::Bmi2:
				return probeBmi2();
			case Feature::Lzcnt:
				return probeLzcnt();
			case Feature::Avx512F:
				return probeAvx512F();
			case Feature::Avx512Dq:
				return probeAvx512Dq();
			case Feature::Avx512Cd:
				return probeAvx512Cd();
			case Feature::Avx512Bw:
				return probeAvx512Bw();
			case Feature::Avx512Vl:
				return probeAvx512Vl();
			case Feature::Count:
				break;
			}
			return false;
		}
	}

	bool runs(Feature feature) noexcept
	{
		__try {
			return runProbe(feature);
		} __except (GetExceptionCode() == EXCEPTION_ILLEGAL_INSTRUCTION ? EXCEPTION_EXECUTE_HANDLER : EXCEPTION_CONTINUE_SEARCH) {
			return false;
		}
	}
}
