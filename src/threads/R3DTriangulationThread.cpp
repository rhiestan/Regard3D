/**
 * Copyright (C) 2015 Roman Hiestand
 * 
 * Permission is hereby granted, free of charge, to any person obtaining a copy of this software
 * and associated documentation files (the "Software"), to deal in the Software without restriction,
 * including without limitation the rights to use, copy, modify, merge, publish, distribute,
 * sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all copies or substantial
 * portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT
 * LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY,
 * WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
 * SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#include "CommonIncludes.h"
#include "Regard3DMainFrame.h"
#include "R3DTriangulationThread.h"
#include "R3DProject.h"
#include "R3DOpenMVGOptions.h"
#include "Regard3DFeatures.h"
#include "OpenMVGHelper.h"

// boost
#include <boost/accumulators/accumulators.hpp>
#include <boost/accumulators/statistics/stats.hpp>
#include <boost/accumulators/statistics/median.hpp>
#include <boost/accumulators/statistics/min.hpp>
#include <boost/accumulators/statistics/max.hpp>
#include <boost/accumulators/statistics/mean.hpp>

// OpenMVG
#if defined(R3D_USE_OPENMVG_PRE08)
#include "software/SfM/SfMIncrementalEngine.hpp"
#include "software/globalSfM/SfMGlobalEngine.hpp"
#else
#include "openMVG/sfm/sfm.hpp"
#include "openMVG/sfm/pipelines/global/sfm_global_engine_relative_motions.hpp"
#include "openMVG/sfm/pipelines/sequential/sequential_SfM2.hpp"
#include "openMVG/sfm/pipelines/sequential/SfmSceneInitializerMaxPair.hpp"
#include "openMVG/sfm/pipelines/sequential/SfmSceneInitializerStellar.hpp"
#include "software/SfM/SfMPlyHelper.hpp"
#endif

#include "openMVG/cameras/Cameras_Common_command_line_helper.hpp"
#include "openMVG/system/timer.hpp"
#include "third_party/stlplus3/filesystemSimplified/file_system.hpp"

using namespace openMVG;
using namespace openMVG::cameras;
using namespace openMVG::sfm;

namespace
{
	// The dialog stores the refinement options as indices into the tables of
	// R3DOpenMVGOptions, whose strings are what openMVG_main_SfM is given on
	// its command line. openMVG turns them into the enums with the two
	// functions below, so feeding it the same strings makes both engines
	// read one setting the same way.
	openMVG::cameras::Intrinsic_Parameter_Type intrinsicRefinementType(
		const R3DOpenMVGTriangulationParams &params, bool refineIntrinsics)
	{
		if(!refineIntrinsics)
			return openMVG::cameras::Intrinsic_Parameter_Type::NONE;

		const wxString name(R3DOpenMVGOptions::intrinsicRefinementName(params.intrinsicRefinement_));
		return openMVG::cameras::StringTo_Intrinsic_Parameter_Type(
			std::string(name.mb_str()));
	}

	// -t and -r of openMVG_main_SfM. The dialog stores openMVG's own enum
	// values, the very numbers the executable is given on its command line.
	openMVG::ETriangulationMethod triangulationMethod(
		const R3DOpenMVGTriangulationParams &params)
	{
		const openMVG::ETriangulationMethod method =
			static_cast<openMVG::ETriangulationMethod>(params.triangulationMethod_);

		return (openMVG::isValid(method) ? method : openMVG::ETriangulationMethod::DEFAULT);
	}

	openMVG::resection::SolverType resectionMethod(
		const R3DOpenMVGTriangulationParams &params)
	{
		// This enum has no isValid of its own, and openMVG_main_SfM casts the
		// number without looking, so check the range here
		if(params.resectionMethod_ < static_cast<int>(openMVG::resection::SolverType::DLT_6POINTS)
			|| params.resectionMethod_ > static_cast<int>(openMVG::resection::SolverType::UP2P_KUKELOVA_ACCV10))
			return openMVG::resection::SolverType::DEFAULT;

		return static_cast<openMVG::resection::SolverType>(params.resectionMethod_);
	}

	// -M: which filtered matches the reconstruction is built from. Empty is
	// the dialog's "automatic", which is the file the method expects.
	std::string matchesFileName(const R3DOpenMVGTriangulationParams &params,
		R3DProject::R3DTriangulationAlgorithm algorithm)
	{
		const wxString name(R3DOpenMVGOptions::matchesFileName(params.matchesFile_));
		if(!name.IsEmpty())
			return std::string(name.mb_str());

		return (algorithm == R3DProject::R3DTriangulationAlgorithm::R3DTA_Global
			? "matches.e.txt" : "matches.f.txt");
	}

	// -c of openMVG_main_SfM: the model given to views whose intrinsics are
	// not known. The dialog stores openMVG's own EINTRINSIC value, so a
	// project written by a newer build cannot mean anything unexpected here.
	// Read by the incremental engines only, the global one has no use for it.
	openMVG::cameras::EINTRINSIC unknownCameraType(
		const R3DOpenMVGTriangulationParams &params)
	{
		const openMVG::cameras::EINTRINSIC model =
			static_cast<openMVG::cameras::EINTRINSIC>(params.cameraModel_);

		return (openMVG::cameras::isPinhole(model)
			? model : openMVG::cameras::PINHOLE_CAMERA_RADIAL3);
	}

	// Read by the newer incremental engine only, see sequential_SfM2.cpp.
	// The other two ignore it, with openMVG_main_SfM just as much as here.
	openMVG::sfm::Extrinsic_Parameter_Type extrinsicRefinementType(
		const R3DOpenMVGTriangulationParams &params)
	{
		const wxString name(R3DOpenMVGOptions::extrinsicRefinementName(params.extrinsicRefinement_));
		return openMVG::sfm::StringTo_Extrinsic_Parameter_Type(
			std::string(name.mb_str()));
	}
}

R3DTriangulationThread::R3DTriangulationThread()
	: wxThread(wxTHREAD_JOINABLE)
   , pProject_(nullptr)
   , pTriangulation_(nullptr)
	, algorithm_(R3DProject::R3DTriangulationAlgorithm::R3DTA_Incremental2)
	, initialPairA_(0)
	, initialPairB_(0)
	, rotAveraging_(2)
	, transAveraging_(1)
	, refineIntrinsics_(true)
	, useGPSInfo_(false)
	, triInitialization_(R3DProject::R3DTriangulationInitialization::R3DTI_MaxPair)
	, finishExternalOnly_(false)
	, movedToLocalOrigin_(false)
	, isOK_(true)
	, wasCancelled_(false)
{
}

R3DTriangulationThread::~R3DTriangulationThread()
{
}

void R3DTriangulationThread::setMainFrame(Regard3DMainFrame *pMainFrame)
{
	pMainFrame_ = pMainFrame;
}

void R3DTriangulationThread::setParameters(R3DProject::R3DTriangulationAlgorithm algorithm,
	int initialPairA, int initialPairB,
	int rotAveraging, int transAveraging,
	bool refineIntrinsics, bool useGPSInfo,
	R3DProject::R3DTriangulationInitialization triInitialization,
	const R3DOpenMVGTriangulationParams &openMVGParams)
{
	algorithm_ = algorithm;
	initialPairA_ = initialPairA;
	initialPairB_ = initialPairB;
	rotAveraging_ = rotAveraging;
	transAveraging_ = transAveraging;
	refineIntrinsics_ = refineIntrinsics;
	useGPSInfo_ = useGPSInfo;
	triInitialization_ = triInitialization;
	openMVGParams_ = openMVGParams;
}

void R3DTriangulationThread::setTriangulation(R3DProject *pProject, R3DProject::Triangulation *pTriangulation)
{
	pProject_ = pProject;
	pTriangulation_ = pTriangulation;
	pProject_->getProjectPathsTri(paths_, pTriangulation_);
}

bool R3DTriangulationThread::startTriangulationThread()
{
	this->Create();
	this->Run();

	return true;
}

void R3DTriangulationThread::stopTriangulationThread()
{
	wxThread::ExitCode exitCode = this->Wait();
}

void R3DTriangulationThread::setExternalResult(bool isOK, const wxString &errorMessage,
	wxTimeSpan runTime, bool wasCancelled)
{
	finishExternalOnly_ = true;
	isOK_ = isOK;
	errorMessage_ = errorMessage;
	externalRunTime_ = runTime;
	wasCancelled_ = wasCancelled;
}

/**
 * Colorizes what openMVG_main_SfM reconstructed and collects the statistics.
 */
void R3DTriangulationThread::finishExternalTriangulation()
{
	if(!isOK_)
		return;			// The executable failed, nothing was written

	const std::string sOutDir(paths_.relativeOutPath_);

	updateProgressBar(0.8f, wxT("Colorize tracks"));

	openMVG::sfm::SfM_Data sfm_data;
	if(!openMVG::sfm::Load(sfm_data, paths_.relativeTriSfmDataFilename_,
		openMVG::sfm::ESfM_Data(openMVG::sfm::ALL)))
	{
		isOK_ = false;
		errorMessage_ = wxT("Could not read the reconstruction openMVG_main_SfM wrote.");
		return;
	}

	if(!moveToLocalOrigin(sfm_data, sOutDir))
		return;
	if(movedToLocalOrigin_
		&& (!openMVG::sfm::Save(sfm_data, paths_.relativeTriSfmDataFilename_,
				openMVG::sfm::ESfM_Data(openMVG::sfm::ALL))
			|| !openMVG::sfm::Save(sfm_data,
				stlplus::create_filespec(sOutDir, "cloud_and_poses", ".ply"),
				openMVG::sfm::ESfM_Data(openMVG::sfm::ALL))))
	{
		isOK_ = false;
		errorMessage_ = wxT("Error while writing the reconstruction moved to the origin.");
		return;
	}

	std::vector<openMVG::Vec3> vec_3dPoints, vec_tracksColor, vec_camPosition;
	OpenMVGHelper::ColorizeTracks(sfm_data, vec_3dPoints, vec_tracksColor);
	OpenMVGHelper::GetCameraPositions(sfm_data, vec_camPosition);

	updateProgressBar(0.9f, wxT("Exporting model"));

	if(!openMVG::plyHelper::exportToPly(vec_3dPoints, vec_camPosition,
		stlplus::create_filespec(sOutDir, "FinalColorized", ".ply"), &vec_tracksColor))
	{
		isOK_ = false;
		errorMessage_ = wxT("Error while writing model file.");
		return;
	}

	prepareResultStrings(sfm_data, sfm_data.GetViews().size(), externalRunTime_);
}

/**
 * Keeps GPS reconstructions within the reach of 32 bit coordinates.
 *
 * Sets isOK_ and errorMessage_ when it returns false.
 */
bool R3DTriangulationThread::moveToLocalOrigin(openMVG::sfm::SfM_Data &sfm_data, const std::string &outDir)
{
	if(!OpenMVGHelper::moveToLocalOrigin(sfm_data, outDir, movedToLocalOrigin_))
	{
		isOK_ = false;
		errorMessage_ = wxT("Error while writing local_frame_origin.txt.");
		return false;
	}

	return true;
}

wxThread::ExitCode R3DTriangulationThread::Entry()
{
	R3DProject *pProject = R3DProject::getInstance();
	wxASSERT(pProject != NULL);

	if(finishExternalOnly_)
	{
		finishExternalTriangulation();
		sendFinishedEvent();
		return 0;
	}

	isOK_ = true;

	updateProgressBar(-1.f, wxT("Triangulating"));

	wxDateTime beginTime = wxDateTime::UNow();

	if(algorithm_ == R3DProject::R3DTriangulationAlgorithm::R3DTA_Global)
	{
		// The following code is copied from OpenMVG's main_GlobalSfM


		// Copyright (c) 2012, 2013, 2014 Pierre MOULON.

		// This Source Code Form is subject to the terms of the Mozilla Public
		// License, v. 2.0. If a copy of the MPL was not distributed with this
		// file, You can obtain one at http://mozilla.org/MPL/2.0/.

		std::string sImaDirectory(paths_.relativeImagePath_);	//pProject->getRelativeImagePath());
		std::string sMatchesDir(paths_.relativeMatchesPath_);	//pProject->getRelativeMatchesPath());
		std::string sOutDir(paths_.relativeOutPath_);			//pProject->getRelativeOutPath());
		bool bColoredPointCloud = true;

#if defined(R3D_USE_OPENMVG_PRE08)
		int rotAvgMethod = 2;
		if(globalMSTBasedRot_)
			rotAvgMethod = 1;
		GlobalReconstructionEngine to3DEngine(sImaDirectory,
			sMatchesDir,
			sOutDir,
			true, rotAvgMethod);

		if (to3DEngine.Process())
		{
			updateProgressBar(0.8f, wxT("Colorize tracks"));

			//-- Compute color if requested
			const reconstructorHelper & reconstructorHelperRef = to3DEngine.refToReconstructorHelper();
			std::vector<Vec3> vec_tracksColor;
			if (bColoredPointCloud)
			{
				// Compute the color of each track
				to3DEngine.ColorizeTracks(to3DEngine.getTracks(), vec_tracksColor);
			}

			updateProgressBar(0.9f, wxT("Exporting model"));

			//-- Export computed data to disk
			if(!reconstructorHelperRef.exportToPly(
				stlplus::create_filespec(sOutDir, "FinalColorized", ".ply"),
				bColoredPointCloud ? &vec_tracksColor : NULL))
			{
				isOK_ = false;
				errorMessage_ = wxT("Error during exporting model to PLY");
			}

			// Export to openMVG format
			if(!reconstructorHelperRef.ExportToOpenMVGFormat(
				paths_.relativeSfmOutPath_,		//pProject->getRelativeSfMOutPath(),
				to3DEngine.getFilenamesVector(),
				sImaDirectory,
				to3DEngine.getImagesSize(),
				to3DEngine.getTracks(),
				bColoredPointCloud ? &vec_tracksColor : NULL,
				true,
				std::string("generated by the Global OpenMVG Calibration Engine")
				))
			{
				isOK_ = false;
				errorMessage_ = wxT("Error during exporting model to OpenMVG format");
			}

			std::vector<float> residuals;
			std::vector<double> residualsD = to3DEngine.getResiduals();
			for(size_t i = 0; i < residualsD.size(); i++)
				residuals.push_back(static_cast<float>(residualsD[i]));

			wxTimeSpan runTime = wxDateTime::UNow() - beginTime;
			prepareResultStrings(&reconstructorHelperRef, residuals,
				to3DEngine.getFilenamesVector().size(), runTime);
		}
		else
		{
			isOK_ = false;
			errorMessage_ = wxT("Error in global reconstruction engine");
		}
#else
		int iRotationAveragingMethod = openMVG::sfm::ROTATION_AVERAGING_L2;
		if(rotAveraging_ == 1)
			iRotationAveragingMethod = openMVG::sfm::ROTATION_AVERAGING_L1;
		int iTranslationAveragingMethod = openMVG::sfm::TRANSLATION_AVERAGING_L1;
		if(transAveraging_ == 2)
			iTranslationAveragingMethod = openMVG::sfm::TRANSLATION_AVERAGING_L2_DISTANCE_CHORDAL;
		else if(transAveraging_ == 3)
			iTranslationAveragingMethod = openMVG::sfm::TRANSLATION_AVERAGING_SOFTL1;
		bool bRefineIntrinsics = refineIntrinsics_;
		std::string sSfM_Data_Filename(paths_.matchesSfmDataFilename_);

		// Load input SfM_Data scene
		openMVG::sfm::SfM_Data sfm_data;
		if(Load(sfm_data, sSfM_Data_Filename, openMVG::sfm::ESfM_Data(openMVG::sfm::VIEWS | openMVG::sfm::INTRINSICS)))
		{
			std::unique_ptr<openMVG::features::Regions> regions_type(new Regard3DFeatures::R3D_AKAZE_LIOP_Regions);
			// Features reading
			std::shared_ptr<openMVG::sfm::Features_Provider> feats_provider = std::make_shared<openMVG::sfm::Features_Provider>();
			if(feats_provider->load(sfm_data, sMatchesDir, regions_type))
			{
				std::shared_ptr<openMVG::sfm::Matches_Provider> matches_provider = std::make_shared<openMVG::sfm::Matches_Provider>();
				if(matches_provider->load(sfm_data, stlplus::create_filespec(sMatchesDir,
					matchesFileName(openMVGParams_, algorithm_))))
				{
					if(!stlplus::folder_exists(sOutDir))
						stlplus::folder_create(sOutDir);

					openMVG::sfm::GlobalSfMReconstructionEngine_RelativeMotions sfmEngine(
						sfm_data,
						sOutDir,
						stlplus::create_filespec(sOutDir, "Reconstruction_Report.html"));

					// Configure the features_provider & the matches_provider
					sfmEngine.SetFeaturesProvider(feats_provider.get());
					sfmEngine.SetMatchesProvider(matches_provider.get());

					// Configure reconstruction parameters
					//sfmEngine.Set_bFixedIntrinsics(!bRefineIntrinsics);
					sfmEngine.Set_Intrinsics_Refinement_Type(
						intrinsicRefinementType(openMVGParams_, bRefineIntrinsics));
					sfmEngine.Set_Use_Motion_Prior(useGPSInfo_);

					// Configure motion averaging method
					sfmEngine.SetRotationAveragingMethod(
						openMVG::sfm::ERotationAveragingMethod(iRotationAveragingMethod));
					sfmEngine.SetTranslationAveragingMethod(
						openMVG::sfm::ETranslationAveragingMethod(iTranslationAveragingMethod));

					if(sfmEngine.Process())
					{
						Generate_SfM_Report(sfmEngine.Get_SfM_Data(),
							stlplus::create_filespec(sOutDir, "SfMReconstruction_Report.html"));

						SfM_Data result(sfmEngine.Get_SfM_Data());
						moveToLocalOrigin(result, sOutDir);

						updateProgressBar(0.7f, wxT("Exporting results to disk"));

						//-- Export to disk computed scene (data & visualizable results)
						//std::cout << "...Export SfM_Data to disk." << std::endl;
						Save(result,
							stlplus::create_filespec(sOutDir, "sfm_data", ".bin"),
							openMVG::sfm::ESfM_Data(openMVG::sfm::ALL));

						Save(result,
							stlplus::create_filespec(sOutDir, "cloud_and_poses", ".ply"),
							openMVG::sfm::ESfM_Data(openMVG::sfm::ALL));

						updateProgressBar(0.8f, wxT("Colorize tracks"));

						// Compute the scene structure color
						std::vector<Vec3> vec_3dPoints, vec_tracksColor, vec_camPosition;
						OpenMVGHelper::ColorizeTracks(result, vec_3dPoints, vec_tracksColor);
						OpenMVGHelper::GetCameraPositions(result, vec_camPosition);

						updateProgressBar(0.9f, wxT("Exporting model"));

						// Export the SfM_Data scene in the expected format
						if(!plyHelper::exportToPly(vec_3dPoints, vec_camPosition,
							stlplus::create_filespec(sOutDir, "FinalColorized", ".ply"), &vec_tracksColor))
						{
							isOK_ = false;
							errorMessage_ = wxT("Error while writing model file.");
						}

						wxTimeSpan runTime = wxDateTime::UNow() - beginTime;
						prepareResultStrings(result,
							sfm_data.GetViews().size(), runTime);
					}
					else
					{
						isOK_ = false;
						errorMessage_ = wxT("Error in global reconstruction engine.");
					}
				}
				else
				{
					isOK_ = false;
					errorMessage_ = wxT("Invalid matches file.");
				}
			}
			else
			{
				isOK_ = false;
				errorMessage_ = wxT("Invalid features.");
				//std::cerr << std::endl
				//	<< "Invalid features." << std::endl;
				//return EXIT_FAILURE;
			}

		}
		else
		{
			isOK_ = false;
			errorMessage_ = wxT("The input SfM_Data file cannot be read.");
			//			std::cerr << std::endl
			//				<< "The input SfM_Data file \"" << sSfM_Data_Filename << "\" cannot be read." << std::endl;
			//			return EXIT_FAILURE;
		}
#endif

	}
	else
	{
		// The following code is copied form OpenMVG's main_incrementalSfM

		// Copyright (c) 2012, 2013 Pierre MOULON.

		// This Source Code Form is subject to the terms of the Mozilla Public
		// License, v. 2.0. If a copy of the MPL was not distributed with this
		// file, You can obtain one at http://mozilla.org/MPL/2.0/.

		std::string sImaDirectory(paths_.relativeImagePath_);			//pProject->getRelativeImagePath());
		std::string sMatchesDir(paths_.relativeMatchesPath_);			//pProject->getRelativeMatchesPath());
		std::string sOutDir(paths_.relativeOutPath_);					//pProject->getRelativeOutPath());
		bool bRefinePPandDisto = true;
		bool bColoredPointCloud = true;

#if defined(R3D_USE_OPENMVG_PRE08)
		//openMVG::Timer timer;
		IncrementalReconstructionEngine to3DEngine(sImaDirectory,
			sMatchesDir, sOutDir, true);

		std::pair<size_t,size_t> initialPair(initialPairA_, initialPairB_);
		to3DEngine.setInitialPair(initialPair);
		to3DEngine.setIfRefinePrincipalPointAndRadialDisto(bRefinePPandDisto);

		if (to3DEngine.Process())
		{
	//		std::cout << std::endl << " Ac-Sfm took (s): " << timer.elapsed() << "." << std::endl;

			updateProgressBar(0.8f, wxT("Colorize tracks"));

			const reconstructorHelper & reconstructorHelperRef = to3DEngine.refToReconstructorHelper();
			std::vector<Vec3> vec_tracksColor;
			if (bColoredPointCloud)
			{
				// Compute the color of each track
				to3DEngine.ColorizeTracks(vec_tracksColor);
			}

			updateProgressBar(0.9f, wxT("Exporting model"));

			if(!reconstructorHelperRef.exportToPly(
				stlplus::create_filespec(sOutDir, "FinalColorized", ".ply"),
				bColoredPointCloud ? &vec_tracksColor : NULL))
			{
				isOK_ = false;
				errorMessage_ = wxT("Error during exporting model to PLY");
			}

			// Export to openMVG format
			if(!reconstructorHelperRef.ExportToOpenMVGFormat(
				paths_.relativeSfmOutPath_,		//pProject->getRelativeSfMOutPath(),
				to3DEngine.getFilenamesVector(),
				sImaDirectory,
				to3DEngine.getImagesSize(),
				to3DEngine.getTracks(),
				bColoredPointCloud ? &vec_tracksColor : NULL,
				true,
				std::string("generated by the Sequential OpenMVG Calibration Engine")
			))
			{
				isOK_ = false;
				errorMessage_ = wxT("Error during exporting model to OpenMVG format");
			}

			std::vector<float> residuals = to3DEngine.getResiduals();
			wxTimeSpan runTime = wxDateTime::UNow() - beginTime;
			prepareResultStrings(&reconstructorHelperRef, residuals,
				to3DEngine.getFilenamesVector().size(), runTime);
		}
		else
		{
			isOK_ = false;
			errorMessage_ = wxT("Error in incremental reconstruction engine");
		}
#else
		std::string sSfM_Data_Filename(paths_.matchesSfmDataFilename_);
		const openMVG::cameras::EINTRINSIC i_User_camera_model = unknownCameraType(openMVGParams_);
		bool bRefineIntrinsics = refineIntrinsics_;

		// Load input SfM_Data scene
		openMVG::sfm::SfM_Data sfm_data;
		if(Load(sfm_data, sSfM_Data_Filename, openMVG::sfm::ESfM_Data(openMVG::sfm::VIEWS | openMVG::sfm::INTRINSICS)))
		{
			std::unique_ptr<openMVG::features::Regions> regions_type(new Regard3DFeatures::R3D_AKAZE_LIOP_Regions);
			// Features reading
			std::shared_ptr<openMVG::sfm::Features_Provider> feats_provider = std::make_shared<openMVG::sfm::Features_Provider>();
			if(feats_provider->load(sfm_data, sMatchesDir, regions_type))
			{
				std::shared_ptr<openMVG::sfm::Matches_Provider> matches_provider = std::make_shared<openMVG::sfm::Matches_Provider>();
				if(matches_provider->load(sfm_data, stlplus::create_filespec(sMatchesDir,
					matchesFileName(openMVGParams_, algorithm_))))
				{
					if(!stlplus::folder_exists(sOutDir))
						stlplus::folder_create(sOutDir);

					if(algorithm_ == R3DProject::R3DTriangulationAlgorithm::R3DTA_Incremental1)
					{
						openMVG::sfm::SequentialSfMReconstructionEngine sfmEngine(
							sfm_data,
							sOutDir,
							stlplus::create_filespec(sOutDir, "Reconstruction_Report.html"));

						// Configure the features_provider & the matches_provider
						sfmEngine.SetFeaturesProvider(feats_provider.get());
						sfmEngine.SetMatchesProvider(matches_provider.get());

						// Configure reconstruction parameters
						//sfmEngine.Set_bFixedIntrinsics(!bRefineIntrinsics);
						sfmEngine.Set_Intrinsics_Refinement_Type(
							intrinsicRefinementType(openMVGParams_, bRefineIntrinsics));
						sfmEngine.Set_Use_Motion_Prior(useGPSInfo_);

						sfmEngine.SetUnknownCameraType(i_User_camera_model);
						sfmEngine.SetTriangulationMethod(triangulationMethod(openMVGParams_));
						sfmEngine.SetResectionMethod(resectionMethod(openMVGParams_));

						// Handle Initial pair parameter
						Pair initialPairIndex(initialPairA_, initialPairB_);
						sfmEngine.setInitialPair(initialPairIndex);

						if(sfmEngine.Process())
						{
							//std::cout << std::endl << " Total Ac-Sfm took (s): " << timer.elapsed() << std::endl;

							//std::cout << "...Generating SfM_Report.html" << std::endl;
							Generate_SfM_Report(sfmEngine.Get_SfM_Data(),
								stlplus::create_filespec(sOutDir, "SfMReconstruction_Report.html"));

							SfM_Data result(sfmEngine.Get_SfM_Data());
							moveToLocalOrigin(result, sOutDir);

							updateProgressBar(0.7f, wxT("Exporting results to disk"));

							//-- Export to disk computed scene (data & visualizable results)
							//std::cout << "...Export SfM_Data to disk." << std::endl;
							Save(result,
								stlplus::create_filespec(sOutDir, "sfm_data", ".bin"),
								openMVG::sfm::ESfM_Data(openMVG::sfm::ALL));

							Save(result,
								stlplus::create_filespec(sOutDir, "cloud_and_poses", ".ply"),
								openMVG::sfm::ESfM_Data(openMVG::sfm::ALL));

							updateProgressBar(0.8f, wxT("Colorize tracks"));

							// Compute the scene structure color
							std::vector<Vec3> vec_3dPoints, vec_tracksColor, vec_camPosition;
							OpenMVGHelper::ColorizeTracks(result, vec_3dPoints, vec_tracksColor);
							OpenMVGHelper::GetCameraPositions(result, vec_camPosition);

							updateProgressBar(0.9f, wxT("Exporting model"));

							// Export the SfM_Data scene in the expected format
							if(!plyHelper::exportToPly(vec_3dPoints, vec_camPosition, 
								stlplus::create_filespec(sOutDir, "FinalColorized", ".ply"), &vec_tracksColor))
							{
								isOK_ = false;
								errorMessage_ = wxT("Error while writing model file.");
							}

							wxTimeSpan runTime = wxDateTime::UNow() - beginTime;
							prepareResultStrings(result,
								sfm_data.GetViews().size(), runTime);
						}
						else
						{
							isOK_ = false;
							errorMessage_ = wxT("Error in incremental reconstruction engine");
						}

					}
					else
					{
						// Incremental SfM engine 2
						//
						// openMVG_main_SfM knows two initializers more, but
						// AUTO_PAIR is not implemented in openMVG and
						// EXISTING_POSE needs poses that the scene does not
						// have yet at this point, so the dialog offers these
						// two only, whichever engine runs.
						std::unique_ptr<SfMSceneInitializer> scene_initializer;
						if(triInitialization_ == R3DProject::R3DTriangulationInitialization::R3DTI_MaxPair)
							scene_initializer.reset(new SfMSceneInitializerMaxPair(sfm_data,
								feats_provider.get(), matches_provider.get()));
						else
							scene_initializer.reset(new SfMSceneInitializerStellar(sfm_data,
								feats_provider.get(), matches_provider.get()));
						SequentialSfMReconstructionEngine2 sfmEngine(
							scene_initializer.get(),
							sfm_data,
							sOutDir,
							stlplus::create_filespec(sOutDir, "Reconstruction_Report.html"));

						// Configure the features_provider & the matches_provider
						sfmEngine.SetFeaturesProvider(feats_provider.get());
						sfmEngine.SetMatchesProvider(matches_provider.get());

						// Configure reconstruction parameters
						sfmEngine.Set_Intrinsics_Refinement_Type(
							intrinsicRefinementType(openMVGParams_, bRefineIntrinsics));
						sfmEngine.Set_Extrinsics_Refinement_Type(
							extrinsicRefinementType(openMVGParams_));
						sfmEngine.SetUnknownCameraType(EINTRINSIC(i_User_camera_model));
						sfmEngine.SetTriangulationMethod(triangulationMethod(openMVGParams_));
						sfmEngine.SetResectionMethod(resectionMethod(openMVGParams_));
						sfmEngine.Set_Use_Motion_Prior(useGPSInfo_);

						if (sfmEngine.Process())
						{
							//std::cout << "...Generating SfM_Report.html" << std::endl;
							Generate_SfM_Report(sfmEngine.Get_SfM_Data(),
								stlplus::create_filespec(sOutDir, "SfMReconstruction_Report.html"));

							SfM_Data result(sfmEngine.Get_SfM_Data());
							moveToLocalOrigin(result, sOutDir);

							updateProgressBar(0.7f, wxT("Exporting results to disk"));

							//-- Export to disk computed scene (data & visualizable results)
							//std::cout << "...Export SfM_Data to disk." << std::endl;
							Save(result,
								stlplus::create_filespec(sOutDir, "sfm_data", ".bin"),
								openMVG::sfm::ESfM_Data(openMVG::sfm::ALL));

							Save(result,
								stlplus::create_filespec(sOutDir, "cloud_and_poses", ".ply"),
								openMVG::sfm::ESfM_Data(openMVG::sfm::ALL));

							updateProgressBar(0.8f, wxT("Colorize tracks"));

							// Compute the scene structure color
							std::vector<Vec3> vec_3dPoints, vec_tracksColor, vec_camPosition;
							OpenMVGHelper::ColorizeTracks(result, vec_3dPoints, vec_tracksColor);
							OpenMVGHelper::GetCameraPositions(result, vec_camPosition);

							updateProgressBar(0.9f, wxT("Exporting model"));

							// Export the SfM_Data scene in the expected format
							if(!plyHelper::exportToPly(vec_3dPoints, vec_camPosition, 
								stlplus::create_filespec(sOutDir, "FinalColorized", ".ply"), &vec_tracksColor))
							{
								isOK_ = false;
								errorMessage_ = wxT("Error while writing model file.");
							}

							wxTimeSpan runTime = wxDateTime::UNow() - beginTime;
							prepareResultStrings(result,
								sfm_data.GetViews().size(), runTime);
						}
						else
						{
							isOK_ = false;
							errorMessage_ = wxT("Error in incremental reconstruction engine");
						}
					}
				}
				else
				{
					isOK_ = false;
					errorMessage_ = wxT("Invalid matches file.");
				}
			}
			else
			{
				isOK_ = false;
				errorMessage_ = wxT("Invalid features.");
			}
		}
		else
		{
			isOK_ = false;
			errorMessage_ = wxT("The input SfM_Data file cannot be read.");
		}
#endif
	}

	if(isOK_)
	{
		// Export project to SfM_output folder (for MVE)
		OpenMVGHelper::exportOldSfM_output(paths_);
	}

	sendFinishedEvent();

	return 0;
}

using namespace boost::accumulators;
#if defined(R3D_USE_OPENMVG_PRE08)
void R3DTriangulationThread::prepareResultStrings(const openMVG::reconstructorHelper* pReconstructorHelper,
	const std::vector<float> &residuals, size_t numImages, wxTimeSpan runTime)
{
	resultStrings_.Clear();
	if(pReconstructorHelper != NULL)
	{
		wxString cameraStr = wxString::Format(wxT("%d/%d"), 
			static_cast<int>(pReconstructorHelper->map_Camera.size()),
			static_cast<int>(numImages));
		resultStrings_.Add(wxT("Cameras calibrated/total"));
		resultStrings_.Add(cameraStr);

		wxString numPointsStr = wxString::Format(wxT("%d"), 
			static_cast<int>(pReconstructorHelper->map_3DPoints.size()));
		resultStrings_.Add(wxT("Number of 3D points"));
		resultStrings_.Add(numPointsStr);

		pTriangulation_->resultCameras_ = cameraStr;
		pTriangulation_->resultNumberOfTracks_ = numPointsStr;
	}

	if(!residuals.empty())
	{
		accumulator_set<float, stats<tag::median, tag::min, tag::max, tag::mean> > acc;
		for(size_t i = 0; i < residuals.size(); i++)
		{
			acc(residuals[i]);
		}
		wxString residualErrorsString = wxString::Format(wxT("%.3g/%.3g/%.3g/%.3g"), 
			static_cast<double>((boost::accumulators::min)(acc)),
			static_cast<double>((boost::accumulators::max)(acc)),
			static_cast<double>(mean(acc)),
			static_cast<double>(median(acc)));
		resultStrings_.Add(wxT("Residual errors (min/max/avg/median)"));
		resultStrings_.Add(residualErrorsString);
		pTriangulation_->resultResidualErrors_ = residualErrorsString;
	}

	wxString runTimeStr;
	if(runTime.GetHours() > 0)
		runTimeStr = runTime.Format(wxT("%H:%M:%S.%l"));
	else
		runTimeStr = runTime.Format(wxT("%M:%S.%l"));
	resultStrings_.Add(wxT("Elapsed time"));
	resultStrings_.Add(runTimeStr);
	pTriangulation_->runningTime_ = runTimeStr;
}
#else
void R3DTriangulationThread::prepareResultStrings(const openMVG::sfm::SfM_Data &sfm_Data,
	size_t numImages, wxTimeSpan runTime)
{
	resultStrings_.Clear();
	wxString cameraStr = wxString::Format(wxT("%d/%d"),
		static_cast<int>(sfm_Data.GetPoses().size()),
		static_cast<int>(numImages));
	resultStrings_.Add(wxT("Cameras calibrated/total"));
	resultStrings_.Add(cameraStr);

	wxString numPointsStr = wxString::Format(wxT("%d"),
		static_cast<int>(sfm_Data.GetLandmarks().size()));
	resultStrings_.Add(wxT("Number of 3D points"));
	resultStrings_.Add(numPointsStr);

	pTriangulation_->resultCameras_ = cameraStr;
	pTriangulation_->resultNumberOfTracks_ = numPointsStr;

	std::vector<float> residuals;
	OpenMVGHelper::calculateResiduals(sfm_Data, residuals);
	if(!residuals.empty())
	{
		accumulator_set<float, stats<tag::median, tag::min, tag::max, tag::mean> > acc;
		for(size_t i = 0; i < residuals.size(); i++)
		{
			acc(residuals[i]);
		}
		wxString residualErrorsString = wxString::Format(wxT("%.3g/%.3g/%.3g/%.3g"),
			static_cast<double>((boost::accumulators::min)(acc)),
			static_cast<double>((boost::accumulators::max)(acc)),
			static_cast<double>(mean(acc)),
			static_cast<double>(median(acc)));
		resultStrings_.Add(wxT("Residual errors (min/max/avg/median)"));
		resultStrings_.Add(residualErrorsString);
		pTriangulation_->resultResidualErrors_ = residualErrorsString;
	}

	wxString runTimeStr;
	if(runTime.GetHours() > 0)
		runTimeStr = runTime.Format(wxT("%H:%M:%S.%l"));
	else
		runTimeStr = runTime.Format(wxT("%M:%S.%l"));
	resultStrings_.Add(wxT("Elapsed time"));
	resultStrings_.Add(runTimeStr);
	pTriangulation_->runningTime_ = runTimeStr;

	if(movedToLocalOrigin_)
	{
		resultStrings_.Add(wxT("GPS coordinates"));
		resultStrings_.Add(wxT("Moved to the origin, offset in local_frame_origin.txt"));
	}
}
#endif

void R3DTriangulationThread::updateProgressBar(float progress, const wxString &str)
{
	if(pMainFrame_ != NULL)
		pMainFrame_->sendUpdateProgressBarEvent(progress, str);
}

void R3DTriangulationThread::sendFinishedEvent()
{
	if(pMainFrame_ != NULL)
		pMainFrame_->sendTriangulationFinishedEvent();
}
