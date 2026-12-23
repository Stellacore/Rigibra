//
// MIT License
//
// Copyright (c) 2026 Stellacore Corporation
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//


#pragma once

/*! \file
\brief Functions for determining alignment between two coordinate frames

Example:
\snippet test_align.cpp DoxyExample01

*/


#include <type.hpp>

#include <Engabra>

#include <limits>


namespace rigibra
{

/*! Namespace for computing and manipulating coordinate frame mutual alignments.
 *
 * The rigibra::align namespace provides functions that compute the alignment
 * between two assumed coordinate frames as Attitude and Transformation 
 * rigid body transformations operations. The first frame is the "From"
 * frame and represents the domain of the desired transformation. The second
 * frame is the "Into" frame, and represents the range of the desired
 * rigid body transformation.
 *
 * For example, the function, attitudeBetween(), returns a rigid::Attitude
 * instance that transforms vector expressions in the "From" frame into
 * vector expressions in the "Into" frame. I.e. in code...
 * \verbatim
 * rigibra::Attitude const attIntoWrtFrom(....);
 * engabra::g3::Vector const vecInto{ attIntoWrtfrom(vecFrom) };
 * \endverbatim
 *
 * Alignment operations work with directed engabra::g3 entities, specifically
 * with engabra::g3::Vector and engabra::g3::BiVector instances.  There are
 * simple template structures that hold one of these entitites attached to
 * a specific interpretation. The from<VecBivType> and into<VecBivType>
 * structures attach a "domain" or a "range" interpretation, respectively,
 * to the data item with which they are constructed.
 *
 * The exactPair<VecBivType> and closePair<VecBivType> structures associate
 * an interpretation to pairs of "from" and "into" instances. The exactPair
 * structure specifies a from and into entity which a computed transformation
 * will make correspond exctly with each other. The computed transformation
 * will not, in general, be able to make the entities contained in closePair
 * structures align exactly. Instead, the computed transform will make the
 * elements in the closePair structure align "as best possible" while the
 * exactPair alignment is satisified exactly.
 */
namespace align
{
	//! An element value to be as close as possible after alignment.
	template <typename VecBivType>
	struct From
	{
		VecBivType const theItem{};

	}; // From

	//! An element value to be as close as possible after alignment.
	template <typename VecBivType>
	struct Into
	{
		VecBivType const theItem{};

	}; // Into

	//! An element value that will be *exactly* coincident after alignment.
	template <typename VecBivType>
	struct ExactPair
	{
		From<VecBivType> const theFrom{};
		Into<VecBivType> const theInto{};

		inline
		explicit
		ExactPair
			( From<VecBivType> const & from
			, Into<VecBivType> const & into
			)
			: theFrom{ from }
			, theInto{ into }
		{ }

		inline
		explicit
		ExactPair
			( Into<VecBivType> const & into
			, From<VecBivType> const & from
			)
			: theFrom{ from }
			, theInto{ into }
		{ }

	}; // ExactPair

	//! An element value to be as close as possible after alignment.
	template <typename VecBivType>
	struct ClosePair
	{
		From<VecBivType> const theFrom{};
		Into<VecBivType> const theInto{};

		inline
		explicit
		ClosePair
			( From<VecBivType> const & from
			, Into<VecBivType> const & into
			)
			: theFrom{ from }
			, theInto{ into }
		{ }

		inline
		explicit
		ClosePair
			( Into<VecBivType> const & into
			, From<VecBivType> const & from
			)
			: theFrom{ from }
			, theInto{ into }
		{ }

	}; // ClosePair


	//! Attitude that matches exactPair exactly and closePair as best possible.
	template <typename VecBivType>
	inline
	Attitude
	attitudeBetween
		( ExactPair<VecBivType> const & // exactPair
		, ClosePair<VecBivType> const & // closePair
		)
	{
		return null<Attitude>(); // override with template specializations
	}

	//! Index of component in vec that has smallest absolute value
	inline
	std::size_t
	ndxOfSmallestMag
		( engabra::g3::Vector const & vec
		)
	{
		std::array<double, 3u> const mags
			{ std::abs<double>(vec[0])
			, std::abs<double>(vec[1])
			, std::abs<double>(vec[2])
			};
		double ndx{ 0u };
		if (mags[1] < mags[ndx])
		{
			ndx = 1u;
		}
		if (mags[2] < mags[ndx])
		{
			ndx = 2u;
		}
		return ndx;
	}

	inline
	engabra::g3::Spinor
	spinorBetweenFromInto
		( engabra::g3::Vector const & xVec
		, engabra::g3::Vector const & nVec
		)
	{
		using namespace engabra;
		g3::Spinor spinQ{ g3::null<g3::Spinor>() };

		// work entirely with unitary direction vectors
		g3::Vector const xDir{ g3::direction(xVec) };
		g3::Vector const nDir{ g3::direction(nVec) };

		// check for singular condition
		double const xaDot{ g3::dotDub(xDir, nDir) };
		double const numerator{ 1. + xaDot };
		constexpr double tol{ std::numeric_limits<double>::epsilon() };

		g3::Vector mDir{};
		if (numerator < tol) // anti-parallel
		{
			std::size_t const ndxSmallest{ ndxOfSmallestMag(xDir) };
			static std::array<g3::Vector, 3u> const eDirs
				{ g3::e1, g3::e2, g3::e3 };
			g3::Vector const & eDir = eDirs[ndxSmallest];
			mDir = (g3::wedgeBiv(eDir, xDir) * xDir).theVec;
		}
		else // general case
		{
			// compute the vector midway between xDir and nDir
			mDir = g3::direction(xDir + nDir);
			// general case could also use
			// spinQ = g3::one<g3::Spinor>() + nDir * xDir;
			// but working with mid direction unifies with above code
		}

		// use mid direction to compute the half spinor and normalize
		spinQ = mDir * xDir;
		spinQ = g3::direction(spinQ);
		return spinQ;
	}

	/*! Specialization for alignement of two pairs of Vectors
	 *
	 * Application of the computed attitude transformation will align
	 * the exact pair exactly (within numeric tolerance) and will align
	 * the rejection of the close pair vectors relative. I.e.
	 *
	 * For:
	 * \arg exactVecPair{ from<Vector>{fromA}, into<Vector>{intoA} }
	 * \arg closeVecPair{ from<Vector>{fromB}, into<Vector>{intoB} }
	 * The resulting attitude, att, will satisify:
	 * \arg intoA = att(fromA)
	 * \arg (intoB - intoA) = att(fromB - fromA)
	 */
	template <>
	inline
	Attitude
	attitudeBetween
		( ExactPair<engabra::g3::Vector> const & exactVecPair
		, ClosePair<engabra::g3::Vector> const & closeVecPair
		)
	{
		using namespace engabra;

		// exact pair
		g3::Vector const xVec{ g3::direction(exactVecPair.theFrom.theItem) };
		g3::Vector const aVec{ g3::direction(exactVecPair.theInto.theItem) };
		// close pair
		g3::Vector const yVec{ g3::direction(closeVecPair.theFrom.theItem) };
		g3::Vector const bVec{ g3::direction(closeVecPair.theInto.theItem) };

		// compute first spinor to align {a,x}
		g3::Spinor const spinQ{ spinorBetweenFromInto(xVec, aVec) };

		g3::Vector const cRej{ (aVec * g3::wedgeBiv(aVec, bVec)).theVec };
		g3::Vector const zRej{ (xVec * g3::wedgeBiv(xVec, yVec)).theVec };
		g3::Vector const tRej{ (spinQ * zRej * reverse(spinQ)).theVec };

		// compute secondary direction bivectors
		g3::Spinor const spinP{ spinorBetweenFromInto(tRej, cRej) };

		// composite the two rotation steps and return
		g3::Spinor const spinR{ spinP * spinQ };
		return Attitude(spinR);
	}

	/*! Specialization to align bivector pair exactly with vectors for azimuth
	 *
	 */
	/*
	template <>
	inline
	Attitude
	attitudeBetween
		( exactPair<engabra::g3::BiVector> const & exactBivPair
		, closePair<engabra::g3::Vector> const & closeVecPair
		)
	{
		return null<Attitude>();
	}
	*/


} // [align]

} // [rigibra]

