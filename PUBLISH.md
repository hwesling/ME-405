# Publish the Romi portfolio

1. Unzip the package. Look for README.md, index.md, _config.yml, assets/ and firmware/ at the top level.
2. Open the ME-405 repository on GitHub. Under **Settings → Pages → Build and deployment**, check the source. For branch publishing, select **Deploy from a branch**, then choose the branch and folder that should hold the site. If Pages is already publishing from a branch, use its current branch and folder.
3. Return to the repository's **Code** tab and select that branch. Open the chosen folder. For **/(root)**, stay at the top of the branch. For **/docs**, open docs/.
4. Choose **Add file → Upload files**. Upload the extracted contents together and commit the change. Keep the two subfolders and their contents intact. If you have an existing custom _config.yml, merge the title, description, and theme settings.
5. Edit README.md to add the official recording, any additional trial videos, and the measured results. The homepage includes this file automatically. Edit index.md for the page layout and _config.yml for the Cayman theme and site title.
6. Open **Actions** and wait for the Pages build and deployment to finish. Visit [the project site](https://hwesling.github.io/ME-405/). Check the map, each FSM sheet, the video links and the repository link on the page.
7. Open the repository URL you will submit to Canvas. If its landing README is on a different branch or outside docs/, add a clearly labeled portfolio link near the top of that README too. Follow it to the site and back to check the complete submission path.

To update a figure, open its .drawio file in diagrams.net and edit the appropriate sheet. Export that sheet as SVG under the same name in assets/diagrams/, then commit both the drawing and the SVG.

[GitHub Pages publishing source](https://docs.github.com/en/pages/getting-started-with-github-pages/configuring-a-publishing-source-for-your-github-pages-site) · [Jekyll themes on GitHub Pages](https://docs.github.com/en/pages/setting-up-a-github-pages-site-with-jekyll/adding-a-theme-to-your-github-pages-site-using-jekyll)
