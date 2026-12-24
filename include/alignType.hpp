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
\brief Contains data types used in rigibra::align

Example:
\snippet test_align.cpp DoxyExample01

*/


#include <type.hpp>

#include <iostream>
#include <sstream>


namespace rigibra
{

namespace align
{

	//! A directional element to be as close as possible after alignment.
	template <typename DirType>
	struct From
	{
		DirType const theDir{};

	}; // From

	//! A directional element to be as close as possible after alignment.
	template <typename DirType>
	struct Into
	{
		DirType const theDir{};

	}; // Into

	//! A pair of corresponding direction elements (Vectors,Bivectors)
	template <typename DirType>
	struct DirPairFromInto
	{
		From<DirType> const theFrom{};
		Into<DirType> const theInto{};

		inline
		DirType
		fromDir
			() const
		{
			return theFrom.theDir;
		}

		inline
		DirType
		intoDir
			() const
		{
			return theInto.theDir;
		}

	}; // DirPairFromInto

	//! A directional element that will be *exactly* coincident after alignment.
	template <typename DirType>
	struct ExactPair : public DirPairFromInto<DirType>
	{
		inline
		explicit
		ExactPair
			( From<DirType> const & from
			, Into<DirType> const & into
			)
			: DirPairFromInto<DirType>{ from, into }
		{ }

		inline
		explicit
		ExactPair
			( Into<DirType> const & into
			, From<DirType> const & from
			)
			: DirPairFromInto<DirType>{ from, into }
		{ }

	}; // ExactPair

	//! A directional element to be as close as possible after alignment.
	template <typename DirType>
	struct ClosePair : public DirPairFromInto<DirType>
	{
		inline
		explicit
		ClosePair
			( From<DirType> const & from
			, Into<DirType> const & into
			)
			: DirPairFromInto<DirType>{ from, into }
		{ }

		inline
		explicit
		ClosePair
			( Into<DirType> const & into
			, From<DirType> const & from
			)
			: DirPairFromInto<DirType>{ from, into }
		{ }

	}; // ClosePair




} // [align]

} // [rigibra]

namespace
{
	template <typename Type>
	inline
	std::ostream &
	operator<<
		( std::ostream & ostrm
		, rigibra::align::From<Type> const & from
		)
	{
		ostrm << from.theDir;
		return ostrm;
	}

	template <typename Type>
	inline
	std::ostream &
	operator<<
		( std::ostream & ostrm
		, rigibra::align::Into<Type> const & into
		)
	{
		ostrm << into.theDir;
		return ostrm;
	}

	template <typename Type>
	inline
	std::ostream &
	operator<<
		( std::ostream & ostrm
		, rigibra::align::DirPairFromInto<Type> const & pair
		)
	{
		std::ostringstream oss;
		oss
			<< "Into: " << pair.intoDir()
			<< "  "
			<< "From: " << pair.fromDir()
			;
		ostrm << oss.str();
		return ostrm;
	}

} // [anon]


