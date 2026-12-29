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


#include <alignType.hpp>
#include <func.hpp>
#include <type.hpp>

#include <Engabra>

#include <limits>
#include <span>


namespace rigibra
{

/*! \brief Namespace working with coordinate frame mutual alignments.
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
 * a specific interpretation. The from<DirType> and into<DirType>
 * structures attach a "domain" or a "range" interpretation, respectively,
 * to the data item with which they are constructed.
 *
 * The exactPair<DirType> and closePair<DirType> structures associate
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
	//! Index for component of vec that has smallest absolute value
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

	/*! \brief Spinor with rotation spinPlane best aligning of zVec into tVec
	 *
	 * Result is computed as follows:
	 * \arg Project zVec into the spinPlane
	 * \arg Project tVec into the spinPlane
	 * \arg Compute spinor with rotation in spinPlane that aligns zVec's
	 * Projection with tVec's projection.
	 */
	inline
	engabra::g3::Spinor
	spinorInPlaneFromInto
		( engabra::g3::BiVector const & spinPlane
		, engabra::g3::Vector const & zVec
		, engabra::g3::Vector const & tVec
		)
	{
		using namespace engabra;
		g3::Spinor spinP{ g3::null<g3::Spinor>() };

		// project zVec and tVec into spinPlane (each with a quarter
		// turn rotation), then normalized to unitary direction vectors
		g3::Vector const zDir{ g3::direction(g3::dotVec(zVec, spinPlane)) };
		g3::Vector const tDir{ g3::direction(g3::dotVec(tVec, spinPlane)) };

		// check for singular condition (zVec,tVec projections anti-parallel)
		double const ztDot{ g3::dotDub(zDir, tDir) };
		double const halfMag{ 1. + ztDot };
		constexpr double tol{ std::numeric_limits<double>::epsilon() };

		// compute mid direction vector
		g3::Vector mVec{};
		if (halfMag < tol) // anti-parallel
		{
			// set mid vector orthogonal to zDir in the spinPlane
			mVec = (spinPlane * zDir).theVec;
			// spinP = g3::piHalf * g3::direction(spinPlane);
		}
		else // general case
		{
			// compute the vector midway between xDir and nDir
			mVec = zDir + tDir;
			// general case could also use
			// spinP = g3::one<g3::Spinor>() + tDir * zDir;
			// but working with mid direction unifies with above code
		}
		g3::Vector const mDir{ g3::direction(mVec) };

		// use mid direction to compute the half spinor and normalize
		spinP = mDir * zDir;
		return spinP;
	}

	/*! \brief Spinor with shortest path rotation between xVec and nVec
	 *
	 * Result, spinQ, provides rotation that exactly aligns
	 * direction of xVec with direction of nVec via:
	 * \arg direction(nVec) = spinQ * direction(xVec) * reverse(spinQ)
	 */
	inline
	engabra::g3::Spinor
	spinorShortPathFromInto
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
		double const halfMag{ 1. + xaDot };
		constexpr double tol{ std::numeric_limits<double>::epsilon() };

		g3::Vector mVec{};
		if (halfMag < tol) // anti-parallel
		{
			std::size_t const ndxSmallest{ ndxOfSmallestMag(xDir) };
			static std::array<g3::Vector, 3u> const eDirs
				{ g3::e1, g3::e2, g3::e3 };
			g3::Vector const & eDir = eDirs[ndxSmallest];
			mVec = (g3::wedgeBiv(eDir, xDir) * xDir).theVec;
		}
		else // general case
		{
			// compute the vector midway between xDir and nDir
			mVec = xDir + nDir;
			// general case could also use
			// spinQ = g3::one<g3::Spinor>() + nDir * xDir;
			// but working with mid direction unifies with above code
		}
		g3::Vector const mDir{ g3::direction(mVec) };

		// use mid direction to compute the half spinor and normalize
		spinQ = mDir * xDir;
		return spinQ;
	}

	//! Default Template: align exactPair exactly and closePair best possible.
	template <typename ExactType, typename CloseType>
	inline
	Attitude
	attitudeBetween
		( ExactPair<ExactType> const & // exactPair
		, ClosePair<CloseType> const & // closePair
		)
	{
		return null<Attitude>(); // override with template specializations
	}

	/*! \brief Specialization for alignement of two pairs of Vectors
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
		g3::Vector const xDir{ g3::direction(exactVecPair.fromDir()) };
		g3::Vector const aDir{ g3::direction(exactVecPair.intoDir()) };
		// close pair
		g3::Vector const yDir{ g3::direction(closeVecPair.fromDir()) };
		g3::Vector const bDir{ g3::direction(closeVecPair.intoDir()) };

		// compute first spinor to align {a,x}
		g3::Spinor const spinQ{ spinorShortPathFromInto(xDir, aDir) };

		g3::Vector const cRej{ (aDir * g3::wedgeBiv(aDir, bDir)).theVec };
		g3::Vector const zRej{ (xDir * g3::wedgeBiv(xDir, yDir)).theVec };
		g3::Vector const tRej{ (spinQ * zRej * reverse(spinQ)).theVec };

		// compute secondary direction bivectors
		engabra::g3::BiVector const aDual{ g3::e123 * aDir };
		g3::Spinor const spinP{ spinorInPlaneFromInto(aDual, tRej, cRej) };

		// composite the two rotation steps and return
		g3::Spinor const spinR{ spinP * spinQ };
		return Attitude(spinR);
	}

	/*! \brief Specialization for alignement of bivector and vector pairs
	 *
	 * Application of the computed attitude transformation will align
	 * the exact bivectors exactly (within numeric tolerance) and will align
	 * projections of the close pair vectors where the projections are
	 * onto the bivector plane of exact alignment.
	 */
	template <>
	inline
	Attitude
	attitudeBetween
		( ExactPair<engabra::g3::BiVector> const & exactBivPair
		, ClosePair<engabra::g3::Vector> const & closeVecPair
		)
	{
		using namespace engabra;
		// exact pair - as vector duals of bivector pair
		ExactPair<g3::Vector> const exactVecPair
			( From<g3::Vector>{ g3::dual(exactBivPair.fromDir()) }
			, Into<g3::Vector>{ g3::dual(exactBivPair.intoDir()) }
			);
		// then utilize the vector-pair, vector-pair alignment function
		using g3::Vector;
		return attitudeBetween<Vector, Vector>(exactVecPair, closeVecPair);
	}

	/*! \brief Specialization for alignement of vector and bivector pairs
	 *
	 * Application of the computed attitude transformation will align
	 * the exact vectors exactly (within numeric tolerance) and will align
	 * the commutator product of the close bivectors such that it contains
	 * the vector of exact alignment.
	 */
	template <>
	inline
	Attitude
	attitudeBetween
		( ExactPair<engabra::g3::Vector> const & exactVecPair
		, ClosePair<engabra::g3::BiVector> const & closeBivPair
		)
	{
		using namespace engabra;
		// close pair- as vector duals of bivector pair
		ClosePair<g3::Vector> const closeVecPair
			( From<g3::Vector>{ g3::dual(closeBivPair.fromDir()) }
			, Into<g3::Vector>{ g3::dual(closeBivPair.intoDir()) }
			);
		// then utilize the vector-pair, vector-pair alignment function
		using g3::Vector;
		return attitudeBetween<Vector, Vector>(exactVecPair, closeVecPair);
	}

	/*! \brief Specialization for alignement of bivector and bivector pairs
	 *
	 * Application of the computed attitude transformation will align
	 * the exact bivectors exactly (within numeric tolerance) and will
	 * align the commutator product of the close bivectors such that it
	 * is perpendicular to the common exact bivector planes.
	 */
	template <>
	inline
	Attitude
	attitudeBetween
		( ExactPair<engabra::g3::BiVector> const & exactBivPair
		, ClosePair<engabra::g3::BiVector> const & closeBivPair
		)
	{
		using namespace engabra;
		// exact pair - as vector duals of bivector pair
		ExactPair<g3::Vector> const exactVecPair
			( From<g3::Vector>{ g3::dual(exactBivPair.fromDir()) }
			, Into<g3::Vector>{ g3::dual(exactBivPair.intoDir()) }
			);
		// close pair- as vector duals of bivector pair
		ClosePair<g3::Vector> const closeVecPair
			( From<g3::Vector>{ g3::dual(closeBivPair.fromDir()) }
			, Into<g3::Vector>{ g3::dual(closeBivPair.intoDir()) }
			);
		// then utilize the vector-pair, vector-pair alignment function
		using g3::Vector;
		return attitudeBetween<Vector, Vector>(exactVecPair, closeVecPair);
	}

	/*! \brief Determine the offset between point collections.
	 *
	 */
	inline
	Location
	locationBetween
		( ExactPair<engabra::g3::Vector> const & deltaPair
		, Attitude const & attIntoWrtFrom
		)
	{
		using namespace engabra;

		g3::Vector const & fromPnt = deltaPair.fromDir();
		g3::Vector const & intoPnt = deltaPair.intoDir();

		Attitude const attFromWrtInto{ inverse(attIntoWrtFrom) };
		g3::Vector const loc{ fromPnt - attFromWrtInto(intoPnt) };

		return loc;
	}

	/*! \brief Transformation between two sets of points.
	 *
	 * The offset (Location) is determined such that the centroids of
	 * the two collections of points will be coincident after transformation.
	 * The alignment (Attitude) is determined such that:
	 * \arg the plane of the from points transforms into the plane of
	 *      the into points.
	 * \arg the direction from the first point in each collection toward
	 *      the respective centroid aligns after transformation.
	 */
	inline
	Transform
	transformBetweenFromInto
		( std::span<engabra::g3::Vector const> const & fromPnts
		, std::span<engabra::g3::Vector const> const & intoPnts
		)
	{
		Transform xform{};

		//! Centroid and plane and a unique azimuth for three points
		struct ConfigPnt3
		{
			engabra::g3::Vector const theCenter{};
			engabra::g3::BiVector const thePlane{};
			engabra::g3::Vector const theAzim{};

			//! Construct from three points
			inline
			static
			ConfigPnt3
			from
				( std::span<engabra::g3::Vector const> const & pnts
				)
			{
				using namespace engabra;
				g3::Vector center{};
				g3::BiVector plane{};
				g3::Vector azim{};
				if (2u < pnts.size())
				{
					center = (1./3.) * (pnts[0] + pnts[1] + pnts[2]);
					g3::Vector const edge01{ pnts[1] - pnts[0] };
					g3::Vector const edge02{ pnts[2] - pnts[0] };
					plane = g3::wedgeBiv(edge01, edge02);
					azim = center - pnts[0];
				}
				return ConfigPnt3{ center, plane, azim};
			}

			//! True if members are not null
			inline
			bool
			isValid
				() const
			{
				return engabra::g3::isValid(thePlane); // should be sufficient
			}

			//! True if isValid() and the plane and the azimuth are not zero.
			inline
			bool
			isDefined
				() const
			{
				bool okay{ false };
				if (isValid())
				{
					using namespace engabra::g3;
					okay
						=  (! nearlyEquals(thePlane, zero<BiVector>()) )
						&& (! nearlyEquals(theAzim, zero<Vector>()) )
						;
				}
				return okay;
			}

		}; // ConfigPnt3

		ConfigPnt3 const fromConfig{ ConfigPnt3::from(fromPnts) };
		ConfigPnt3 const intoConfig{ ConfigPnt3::from(intoPnts) };

		if (fromConfig.isDefined() && intoConfig.isDefined())
		{
			using namespace engabra;

			// align the bivector planes exactly
			ExactPair<g3::BiVector> const exactPair
				{ From<g3::BiVector>{ fromConfig.thePlane }
				, Into<g3::BiVector>{ intoConfig.thePlane }
				};

			// align the azimuth closely (shold be exact since in the plane)
			ClosePair<g3::Vector> const closePair
				{ From<g3::Vector>{ fromConfig.theAzim }
				, Into<g3::Vector>{ intoConfig.theAzim }
				};

			ExactPair<g3::Vector> const deltaPair
				{ From<g3::Vector>{ fromConfig.theCenter }
				, Into<g3::Vector>{ intoConfig.theCenter }
				};

			// compute fit alignment and offset
			Attitude const att{ attitudeBetween(exactPair, closePair) };
			Location const loc{ locationBetween(deltaPair, att) };
			xform = Transform{ loc, att };
		}

		return xform;
	}


} // [align]

} // [rigibra]

