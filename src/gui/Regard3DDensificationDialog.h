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
#ifndef REGARD3DDENSIFICATIONDIALOG_H
#define REGARD3DDENSIFICATIONDIALOG_H

#include "Regard3DMainFrameBase.h"
#include "R3DProject.h"

class Regard3DDensificationDialog: public Regard3DDensificationDialogBase
{
public:
	Regard3DDensificationDialog(wxWindow *pParent);
	virtual ~Regard3DDensificationDialog();

	// Call before ShowModal() when the triangulation this densifies is
	// COLMAP-native: only COLMAP and OpenMVS (through image_undistorter and
	// InterfaceCOLMAP) can read its sparse model, so CMVS/PMVS, MVE and SMVS -
	// which all need an OpenMVG sfm_data.bin/export that was never written -
	// are not offered as choices that would only fail.
	void setColmapTriangulation(bool colmapTriangulation);

	void getResults(R3DProject::Densification *pDensification);

protected:
	virtual void OnInitDialog( wxInitDialogEvent& event );
	virtual void OnR3DMVSPresetChoice( wxCommandEvent& event );
	virtual void OnR3DMVSOutlierFilterChoice( wxCommandEvent& event );
	virtual void OnR3DMVSFloatingNoiseChoice( wxCommandEvent& event );
	virtual void OnR3DMVSNormalAgreementChoice( wxCommandEvent& event );
	virtual void OnR3DMVSPointDensityChoice( wxCommandEvent& event );
	virtual void OnUseCMVSCheckBox( wxCommandEvent& event );
	virtual void OnPMVSLevelSliderScroll( wxScrollEvent& event );
	virtual void OnPMVSCellSizeSliderScroll( wxScrollEvent& event );
	virtual void OnPMVSThresholdSliderScroll( wxScrollEvent& event );
	virtual void OnPMVSWSizeSliderScroll( wxScrollEvent& event );
	virtual void OnPMVSMinImageNumSliderScroll( wxScrollEvent& event );
	virtual void OnMVEScaleSliderScroll( wxScrollEvent& event );
	virtual void OnMVEFilterWidthSliderScroll( wxScrollEvent& event );
	virtual void OnSMVSInputScaleSliderScroll( wxScrollEvent& event );
	virtual void OnSMVSOutputScaleSliderScroll( wxScrollEvent& event );
	virtual void OnSMVSSurfaceSmoothingFactorSliderScroll( wxScrollEvent& event );
	virtual void OnColmapMaxImageSizeSliderScroll( wxScrollEvent& event );
	virtual void OnColmapWindowRadiusSliderScroll( wxScrollEvent& event );
	virtual void OnColmapMaxReprojErrorSliderScroll( wxScrollEvent& event );
	virtual void OnOpenMVSResolutionLevelSliderScroll( wxScrollEvent& event );
	virtual void OnOpenMVSNumberViewsSliderScroll( wxScrollEvent& event );
	virtual void OnOpenMVSNumberViewsFuseSliderScroll( wxScrollEvent& event );

	void updateR3DMVSInfoText();
	void updatePMVSLevelText();
	void updatePMVSCellSizeText();
	void updatePMVSThresholdText();
	void updatePMVSWSizeText();
	void updatePMVSMinImageNumText();
	void updateMVEScaleText();
	void updateMVEFilterWidthText();
	void updateSMVSInputScaleText();
	void updateSMVSOutputScaleText();
	void updateSMVSSurfaceSmoothingFactorText();
	void updateColmapMaxImageSizeText();
	void updateColmapWindowRadiusText();
	void updateColmapMaxReprojErrorText();
	void updateColmapUseCudaCheckBox();
	void updateOpenMVSResolutionLevelText();
	void updateOpenMVSNumberViewsText();
	void updateOpenMVSNumberViewsFuseText();

	// Takes a method page out of the choicebook without destroying it, so
	// getResults() can keep reading its controls
	void removeMethodPage(wxWindow *pPage);

private:
	bool colmapTriangulation_;

	DECLARE_EVENT_TABLE()
};

#endif
